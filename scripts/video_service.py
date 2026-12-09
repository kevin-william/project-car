"""Notebook viewer: one camera connection shared by all browser clients."""
import argparse
from http.server import ThreadingHTTPServer
import signal
import threading
from urllib.parse import urlsplit

from car_service import Handler as ControlHandler
from car_video import VideoRelay


class Handler(ControlHandler):
    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/":
            body = self.server.page
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Security-Policy",
                             "default-src 'self'; style-src 'self' 'unsafe-inline'; "
                             "script-src 'self' 'unsafe-inline'; img-src 'self'")
            self.end_headers()
            self.wfile.write(body)
        elif path == "/video/status":
            self.respond(200, self.server.video.status())
        elif path == "/video.mjpeg":
            self.stream_video(self.server.video)
        elif path == "/snapshot.jpg":
            frame = self.server.video.next_frame(-1)
            if frame is None:
                self.respond(503, {"error": "video_stale"})
                return
            jpeg = frame[1]
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpeg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(jpeg)
        else:
            self.respond(404, {"error": "not_found"})

    def do_POST(self):
        self.respond(405, {"error": "method_not_allowed"})


def camera_source(address):
    url = urlsplit(address)
    if url.scheme != "http" or not url.hostname or url.username or url.password or url.query or url.fragment:
        raise ValueError("Use http://CAMERA_IP or http://CAMERA_IP:81/stream.")
    host = f"[{url.hostname}]" if ":" in url.hostname else url.hostname
    if url.path in ("", "/"):
        return f"http://{host}:81/stream"
    if url.path != "/stream":
        raise ValueError("Expected camera base URL or /stream.")
    return address


def create_server(address, video):
    from pathlib import Path

    server = ThreadingHTTPServer(address, Handler)
    server.video = video
    server.video_slots = threading.BoundedSemaphore(4)
    server.page = Path(__file__).with_name("video_viewer.html").read_bytes()
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default="http://esp32cam.local")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8080)
    args = parser.parse_args()
    try:
        source = camera_source(args.camera)
    except ValueError as error:
        parser.error(str(error))
    video = VideoRelay(source, max_age=1.0, read_timeout=3.0)
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    with create_server((args.bind, args.port), video) as server:
        video.start()
        print(f"Viewer: http://{args.bind}:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            video.close()


if __name__ == "__main__":
    main()
