"""Decode video and persist ordered frame capture sessions."""

import json
import math
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from urllib.parse import urlsplit

import av
import numpy as np
from PIL import Image


class CaptureError(Exception):
    """A capture session cannot continue."""


@dataclass(frozen=True)
class Frame:
    pixels: np.ndarray
    source_time_s: float | None


def is_live(source: str) -> bool:
    return urlsplit(source).scheme.lower() in {"http", "https", "rtsp"}


def decode(source: str):
    live = is_live(source)
    options = {"analyzeduration": "500000", "probesize": "32768"} if live else None
    with av.open(source, options=options, timeout=(5.0, 3.0) if live else None) as container:
        if not container.streams.video:
            raise CaptureError("Source has no video stream.")
        for frame in container.decode(video=0):
            received = time.monotonic() if live else frame.time
            yield Frame(frame.to_ndarray(format="bgr24"), received)


class Session:
    def __init__(self, path: Path):
        self.path = path
        self.path.mkdir(parents=True, exist_ok=False)
        (self.path / "images").mkdir()
        self.frames = []
        self._write_manifest(self.frames)

    def _write_manifest(self, frames):
        pending = self.path / "session.json.tmp"
        pending.write_text(
            json.dumps({"version": 1, "frames": frames}, indent=2) + "\n",
            encoding="utf-8",
        )
        pending.replace(self.path / "session.json")

    def save(self, frame: Frame):
        height, width = frame.pixels.shape[:2]
        if self.frames and (width, height) != (
            self.frames[0]["width"], self.frames[0]["height"]
        ):
            raise CaptureError("Video dimensions changed during capture.")
        seq = len(self.frames) + 1
        relative = f"images/{seq:06d}.jpg"
        pending = self.path / f"{relative}.tmp"
        final = self.path / relative
        try:
            Image.fromarray(frame.pixels[:, :, ::-1]).save(pending, format="JPEG", quality=95)
            pending.replace(final)
            record = {
                "file": relative, "seq": seq, "width": width, "height": height,
                "source_time_s": frame.source_time_s,
            }
            updated = [*self.frames, record]
            self._write_manifest(updated)
        except OSError:
            pending.unlink(missing_ok=True)
            final.unlink(missing_ok=True)
            (self.path / "session.json.tmp").unlink(missing_ok=True)
            raise
        self.frames = updated


def capture_file(source: str, session: Session, interval: float):
    if not math.isfinite(interval) or interval <= 0:
        raise CaptureError("Sampling interval must be finite and positive.")
    next_sample = None
    dimensions = None
    for frame in decode(source):
        size = frame.pixels.shape[:2]
        if dimensions is not None and dimensions != size:
            raise CaptureError("Video dimensions changed during capture.")
        dimensions = size
        position = frame.source_time_s
        if position is None:
            continue
        if next_sample is None or position >= next_sample:
            session.save(frame)
            next_sample = position + interval
    if not session.frames:
        raise CaptureError("No video frames with usable timestamps were captured.")


class LiveCapture:
    def __init__(self, source: str):
        self.source = source
        self.latest = None
        self.error = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._read, daemon=True)

    def __enter__(self):
        self._thread.start()
        return self

    def __exit__(self, *_):
        self._stop.set()
        self._thread.join(timeout=6.0)

    def _read(self):
        dimensions = None
        try:
            for frame in decode(self.source):
                if self._stop.is_set():
                    return
                size = frame.pixels.shape[:2]
                if dimensions is not None and dimensions != size:
                    raise CaptureError("Video dimensions changed during capture.")
                dimensions = size
                with self._lock:
                    self.latest = frame
            raise CaptureError("Video stream ended.")
        except (CaptureError, av.FFmpegError, OSError) as error:
            with self._lock:
                self.error = error

    def current(self, max_age: float = 1.0):
        with self._lock:
            self.check()
            frame = self.latest
            if frame is None or time.monotonic() - frame.source_time_s > max_age:
                return None
            return frame

    def check(self):
        if self.error is not None:
            raise CaptureError(f"Video stream failed: {self.error}") from self.error
