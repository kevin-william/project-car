"""Check a camera's HTTP contract and save fresh frames before manual collection."""

import argparse
import io
import json
import time
from pathlib import Path
from urllib.parse import urlsplit
from urllib.request import urlopen

import av
from PIL import Image

from .video import CaptureError, LiveCapture, Session


def check_camera(base_url: str, session_path: Path, *, stream_port: int = 81,
                 frames: int = 3, timeout: float = 15.0):
    address = urlsplit(base_url)
    if address.scheme != "http" or not address.hostname or address.path not in {"", "/"}:
        raise ValueError("Use the camera base URL, for example http://192.168.0.100")
    if frames < 1 or not 1 <= stream_port <= 65535:
        raise ValueError("Frame count must be positive and stream port must be 1..65535.")
    base_url = base_url.rstrip("/")
    with urlopen(base_url + "/status", timeout=5) as response:
        status = json.load(response)
    if status["sleeping"] or status["last_error"] != 0:
        raise CaptureError("Camera is stopped or reports a driver error.")
    expected_size = (status["width"], status["height"])
    with urlopen(base_url + "/capture", timeout=5) as response:
        with Image.open(io.BytesIO(response.read())) as image:
            image.load()
            if image.format != "JPEG" or image.size != expected_size:
                raise CaptureError("Capture JPEG differs from camera status.")
    hostname = address.hostname
    host = f"[{hostname}]" if ":" in hostname else hostname
    stream_url = f"http://{host}:{stream_port}/stream"
    session = Session(session_path)
    deadline = time.monotonic() + timeout
    previous = None
    with LiveCapture(stream_url) as reader:
        while len(session.frames) < frames:
            if time.monotonic() >= deadline:
                raise CaptureError("Timed out waiting for fresh camera frames.")
            frame = reader.current()
            if frame is not None and frame.source_time_s != previous:
                if (frame.pixels.shape[1], frame.pixels.shape[0]) != expected_size:
                    raise CaptureError("Stream resolution differs from camera status.")
                session.save(frame)
                previous = frame.source_time_s
            time.sleep(0.02)
    report = {"status": status, "stream_url": stream_url, "frames_saved": len(session.frames)}
    (session_path / "camera-check.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8"
    )
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base_url")
    parser.add_argument("--session", type=Path, required=True)
    parser.add_argument("--stream-port", type=int, default=81)
    parser.add_argument("--frames", type=int, default=3)
    args = parser.parse_args(argv)
    try:
        print(json.dumps(check_camera(args.base_url, args.session,
                                     stream_port=args.stream_port, frames=args.frames), indent=2))
    except (CaptureError, OSError, av.FFmpegError, ValueError, KeyError) as error:
        parser.exit(1, f"Camera check failed: {error}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
