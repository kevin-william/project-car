"""Keep one MJPEG connection and distribute the latest complete JPEG."""
import threading
import time

from car_control import VideoWatch


class VideoRelay(VideoWatch):
    def __init__(self, url, *, max_age=0.5, read_timeout=0.5):
        super().__init__(url, max_age=max_age, read_timeout=read_timeout)
        self.changed = threading.Condition()
        self.frame = None
        self.sequence = 0

    def start(self):
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.done.is_set():
            self._read()
            if not self.done.wait(0.5):
                with self.changed:
                    self.frame = None
                    self.error = None

    def received(self, jpeg):
        with self.changed:
            super().received(jpeg)
            self.frame = jpeg
            self.sequence += 1
            self.changed.notify_all()

    def next_frame(self, previous):
        with self.changed:
            self.changed.wait_for(
                lambda: self.done.is_set() or (self.sequence != previous and self.frame is not None and self.fresh()),
                timeout=1,
            )
            if self.done.is_set() or self.sequence == previous or self.frame is None or not self.fresh():
                return None
            return self.sequence, self.frame

    def status(self):
        with self.changed:
            age = None if self.last_frame is None else round((time.monotonic() - self.last_frame) * 1000)
            return {'fresh': self.fresh() and self.frame is not None, 'age_ms': age, 'sequence': self.sequence}
