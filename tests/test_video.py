import io
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import av
import numpy as np
import pytest
from PIL import Image

from mapping import video
from mapping.cli import main
from mapping.video import CaptureError, Frame, LiveCapture, Session


def read_manifest(path):
    return json.loads((path / "session.json").read_text(encoding="utf-8"))


def test_capture_real_mp4(tmp_path):
    source = tmp_path / "clip.mp4"
    with av.open(str(source), "w") as output:
        stream = output.add_stream("mpeg4", rate=4)
        stream.width, stream.height, stream.pix_fmt = 64, 48, "yuv420p"
        for index in range(10):
            frame = av.VideoFrame.from_ndarray(
                np.full((48, 64, 3), index * 20, dtype=np.uint8), format="rgb24"
            )
            output.mux(stream.encode(frame))
        output.mux(stream.encode(None))
    session = tmp_path / "replay"
    assert main(["capture", str(source), "--session", str(session)]) == 0
    frames = read_manifest(session)["frames"]
    assert [record["source_time_s"] for record in frames] == [0, 1, 2]
    assert [record["seq"] for record in frames] == [1, 2, 3]
    for record in frames:
        with Image.open(session / record["file"]) as image:
            assert image.size == (64, 48)
            image.verify()
    assert main(["capture", str(source), "--session", str(session)]) == 1
    assert read_manifest(session)["frames"] == frames


def test_mjpeg_disconnect_preserves_confirmed_frames(tmp_path):
    jpeg = io.BytesIO()
    Image.new("RGB", (64, 48), (120, 40, 20)).save(jpeg, "JPEG")
    packet = jpeg.getvalue()
    disconnect = threading.Event()

    class Camera(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()
            part = (
                b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                + str(len(packet)).encode() + b"\r\n\r\n" + packet + b"\r\n"
            )
            try:
                while not disconnect.wait(0.01):
                    self.wfile.write(part)
                    self.wfile.flush()
            except OSError:
                pass

    session = Session(tmp_path / "live")
    with ThreadingHTTPServer(("127.0.0.1", 0), Camera) as server:
        worker = threading.Thread(target=server.serve_forever, daemon=True)
        worker.start()
        try:
            with LiveCapture(f"http://127.0.0.1:{server.server_port}/video") as capture:
                deadline = time.monotonic() + 6
                while (frame := capture.current()) is None and time.monotonic() < deadline:
                    time.sleep(0.02)
                assert frame is not None
                session.save(frame)
                disconnect.set()
                with pytest.raises(CaptureError, match="stream failed"):
                    deadline = time.monotonic() + 6
                    while time.monotonic() < deadline:
                        capture.check()
                        time.sleep(0.02)
        finally:
            disconnect.set()
            server.shutdown()
            worker.join()
    assert len(read_manifest(session.path)["frames"]) == 1
    assert (session.path / "images/000001.jpg").is_file()


def test_stale_frame_is_not_available(monkeypatch):
    capture = LiveCapture("rtsp://camera.test/stream")
    capture.latest = Frame(np.zeros((8, 8, 3), dtype=np.uint8), 10.0)
    monkeypatch.setattr(video.time, "monotonic", lambda: 12.0)
    assert capture.current() is None


def test_capture_rejects_resolution_change(tmp_path, monkeypatch):
    def changed_resolution(_):
        yield Frame(np.zeros((8, 8, 3), dtype=np.uint8), 0.0)
        yield Frame(np.zeros((9, 8, 3), dtype=np.uint8), 0.5)

    monkeypatch.setattr(video, "decode", changed_resolution)
    session = Session(tmp_path / "session")
    with pytest.raises(CaptureError, match="dimensions changed"):
        video.capture_file("recording.mp4", session, 1.0)
    assert len(read_manifest(session.path)["frames"]) == 1


def test_manifest_write_failure_preserves_previous_capture(tmp_path, monkeypatch):
    session = Session(tmp_path / "session")
    frame = Frame(np.zeros((8, 8, 3), dtype=np.uint8), 0.0)
    session.save(frame)
    previous = read_manifest(session.path)

    def disk_full(_):
        raise OSError("disk full")

    monkeypatch.setattr(session, "_write_manifest", disk_full)
    with pytest.raises(OSError, match="disk full"):
        session.save(frame)
    assert read_manifest(session.path) == previous
    assert len(session.frames) == 1
    assert not (session.path / "images/000002.jpg").exists()
    assert not list(session.path.rglob("*.tmp"))


def test_live_resolution_change_invalidates_latest_frame(monkeypatch):
    def changed_resolution(_):
        yield Frame(np.zeros((8, 8, 3), dtype=np.uint8), time.monotonic())
        yield Frame(np.zeros((9, 8, 3), dtype=np.uint8), time.monotonic())

    monkeypatch.setattr(video, "decode", changed_resolution)
    with LiveCapture("http://camera.test/stream") as capture:
        capture._thread.join(timeout=1)
        with pytest.raises(CaptureError, match="dimensions changed"):
            capture.current()


@pytest.mark.parametrize("interval", [0, -1, float("nan"), float("inf")])
def test_invalid_sampling_interval(tmp_path, interval):
    with pytest.raises(CaptureError, match="finite and positive"):
        video.capture_file("unused.mp4", Session(tmp_path / "session"), interval)


def test_cli_live_commands_save_and_finish(tmp_path, monkeypatch):
    import mapping.cli as cli

    class Reader:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def check(self):
            pass

        def current(self):
            return Frame(np.zeros((8, 8, 3), dtype=np.uint8), time.monotonic())

    monkeypatch.setattr(cli, "LiveCapture", lambda _: Reader())
    monkeypatch.setattr(cli.sys, "stdin", io.StringIO("ignored\n\nq\n"))
    session = tmp_path / "manual"
    assert main(["capture", "http://camera.test/stream", "--session", str(session)]) == 0
    assert len(read_manifest(session)["frames"]) == 1
