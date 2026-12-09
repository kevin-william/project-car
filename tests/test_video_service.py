"""Integration tests for notebook viewing through one camera connection."""
import contextlib
import io
import json
from pathlib import Path
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import urlopen

from PIL import Image
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from car_video import VideoRelay
from video_service import camera_source, create_server


@contextlib.contextmanager
def running(server):
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        yield f"http://127.0.0.1:{server.server_port}"
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def until(predicate, timeout=6):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.03)
    raise AssertionError("Condition did not become true before the deadline")


def test_notebook_viewer_shares_stream_and_recovers_after_camera_loss():
    buffer = io.BytesIO()
    Image.new("RGB", (32, 24), (30, 140, 180)).save(buffer, "JPEG")
    jpeg = buffer.getvalue()
    online = threading.Event()
    online.set()

    class Camera(BaseHTTPRequestHandler):
        connections = 0

        def log_message(self, *_):
            pass

        def do_GET(self):
            type(self).connections += 1
            if not online.is_set():
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            try:
                while online.is_set():
                    self.wfile.write(
                        b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                        + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n"
                    )
                    self.wfile.flush()
                    time.sleep(0.05)
            except OSError:
                pass

    camera = ThreadingHTTPServer(("127.0.0.1", 0), Camera)
    with running(camera) as source:
        relay = VideoRelay(source + "/stream", max_age=0.5)
        relay.start()
        viewer = create_server(("127.0.0.1", 0), relay)
        try:
            with running(viewer) as base:
                until(lambda: relay.status()["fresh"])
                with urlopen(base) as response:
                    page = response.read().decode()
                    assert "'/video.mjpeg?t='" in page
                    assert source not in page
                with contextlib.ExitStack() as stack:
                    streams = [
                        stack.enter_context(urlopen(base + "/video.mjpeg", timeout=3))
                        for _ in range(2)
                    ]
                    for stream in streams:
                        assert stream.headers.get_content_type() == "multipart/x-mixed-replace"
                        assert stream.readline().strip() == b"--frame"
                    assert Camera.connections == 1
                with urlopen(base + "/snapshot.jpg") as response:
                    assert response.read() == jpeg
                online.clear()
                until(lambda: not relay.status()["fresh"])
                with pytest.raises(HTTPError) as failure:
                    urlopen(base + "/snapshot.jpg")
                assert failure.value.code == 503
                online.set()
                until(lambda: relay.status()["fresh"])
                with urlopen(base + "/video/status") as response:
                    assert json.load(response)["fresh"] is True
        finally:
            online.clear()
            relay.close()


def test_viewer_available_before_camera_and_limits_clients():
    relay = VideoRelay("http://unused")
    server = create_server(("127.0.0.1", 0), relay)
    with running(server) as base:
        with urlopen(base) as response:
            assert response.status == 200
        with urlopen(base + "/video/status") as response:
            assert json.load(response)["fresh"] is False
        with pytest.raises(HTTPError) as failure:
            urlopen(base + "/video.mjpeg")
        assert failure.value.code == 503
        for _ in range(4):
            assert server.video_slots.acquire(timeout=2)
        with pytest.raises(HTTPError) as failure:
            urlopen(base + "/video.mjpeg")
        assert json.load(failure.value)["error"] == "video_client_limit"


@pytest.mark.parametrize("value,expected", [
    ("http://esp32cam.local", "http://esp32cam.local:81/stream"),
    ("http://192.168.0.59/", "http://192.168.0.59:81/stream"),
    ("http://localhost:99/stream", "http://localhost:99/stream"),
])
def test_camera_address(value, expected):
    assert camera_source(value) == expected


@pytest.mark.parametrize("value", ["file:///video", "http://camera/status", "http://user:pw@camera"])
def test_invalid_camera_address(value):
    with pytest.raises(ValueError):
        camera_source(value)
