"""Serve the carrinho control API on the Raspberry."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import re
import signal
import threading

from car_control import ControlError, Controller, ReserveController
from car_video import VideoRelay


class ControlService:
    def __init__(self, controller, video=None):
        self.controller = controller
        self.video = video
        self.lock = threading.Lock()
        self.session = None

    def execute(self, path, data):
        if not self.lock.acquire(blocking=path == '/stop'):
            return 409, {'error': 'busy'}
        try:
            if path == '/status':
                state = self.controller.request(path)
                return 200, {**state, 'transport': self.transport}
            if path == '/stop':
                self.session = None
                return 200, self.controller.stop()
            if path == '/arm' and self.session is not None:
                return 409, {'error': 'stop_before_rearm'}
            if path == '/drive' and (self.session is None or data['session_id'] != self.session):
                return 409, {'error': 'wrong_session'}
            if path in ('/arm', '/drive') and self.video is not None and not self.video.status()['fresh']:
                if self.session is not None:
                    self.session = None
                    self.controller.stop()
                return 409, {'error': 'video_stale'}
            result = self.controller.request(path, data)
            if path == '/arm':
                session = result.get('session_id')
                if not isinstance(session, str) or not re.fullmatch(r'[0-9a-fA-F]{16}', session) or int(session, 16) == 0:
                    self.session = None
                    raise ControlError('Invalid arm response')
                self.session = session
            return 200, result
        except ControlError:
            if path in ('/arm', '/drive'):
                self.session = None
                try:
                    self.controller.stop()
                except ControlError:
                    pass  # The firmware expires commands locally.
            return 502, {'error': 'controller_unavailable'}
        finally:
            self.lock.release()

    @property
    def transport(self):
        return 'reserve' if isinstance(self.controller, ReserveController) else 'primary'

    def switch(self, candidate):
        if not self.lock.acquire(blocking=False):
            return False
        try:
            if candidate is self.controller:
                return True
            # Confirm the destination is disarmed before admitting commands.
            candidate.stop()
            self.session = None
            self.controller = candidate
            return True
        except ControlError:
            return False
        finally:
            self.lock.release()


class LinkMonitor:
    def __init__(self, service, primary, reserve):
        self.service = service
        self.primary = primary
        self.reserve = reserve
        self.done = threading.Event()
        self.worker = threading.Thread(target=self.run, daemon=True)

    def probe(self):
        try:
            self.primary.request('/heartbeat', {})
            primary = self.primary.request('/status')
        except ControlError:
            primary = None
        if primary is not None and primary.get('reserve_requested') is False:
            self.service.switch(self.primary)
        elif self.reserve is not None and self.service.controller is not self.reserve:
            self.service.switch(self.reserve)

    def run(self):
        while not self.done.is_set():
            self.probe()
            self.done.wait(0.2)

    def close(self):
        self.done.set()
        self.worker.join()


def valid_payload(path, data):
    if not isinstance(data, dict):
        return False
    if path in ('/arm', '/stop'):
        return not data
    limits = {'pan_deg': 180, 'tilt_deg': 180} if path == '/gimbal' else {'linear': 1, 'turn': 1}
    keys = set(limits) if path == '/gimbal' else set(limits) | {'session_id', 'seq'}
    if data.keys() != keys:
        return False
    for name, limit in limits.items():
        value = data[name]
        if type(value) not in (int, float) or not -limit <= value <= limit or not math.isfinite(value):
            return False
    if path == '/drive':
        return (isinstance(data['session_id'], str) and
                bool(re.fullmatch(r'[0-9a-fA-F]{16}', data['session_id'])) and
                type(data['seq']) is int and 1 <= data['seq'] <= 0xffffffff)
    return True


class Handler(BaseHTTPRequestHandler):
    def setup(self):
        super().setup()
        self.connection.settimeout(1)

    def respond(self, status, body):
        payload = json.dumps(body).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path in ('/', '/panel.js'):
            filename, content_type = ('panel.html', 'text/html; charset=utf-8') if self.path == '/' else (
                'panel.js', 'text/javascript; charset=utf-8')
            data = Path(__file__).with_name(filename).read_bytes()
            self.send_response(200)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)
            return
        if self.path in ('/video/status', '/video.mjpeg'):
            video = self.server.control.video
            if video is None:
                self.respond(503, {'error': 'video_unconfigured'})
            elif self.path == '/video/status':
                self.respond(200, video.status())
            else:
                self.stream_video(video)
            return
        if self.path != '/status':
            self.respond(404, {'error': 'not_found'})
            return
        self.respond(*self.server.control.execute(self.path, None))

    def stream_video(self, video):
        if not self.server.video_slots.acquire(blocking=False):
            self.respond(503, {'error': 'video_client_limit'})
            return
        try:
            sample = video.next_frame(-1)
            if sample is None:
                self.respond(503, {'error': 'video_stale'})
                return
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            while sample is not None:
                sequence, jpeg = sample
                self.wfile.write(f'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: {len(jpeg)}\r\n\r\n'.encode())
                self.wfile.write(jpeg + b'\r\n')
                sample = video.next_frame(sequence)
        except OSError:
            pass
        finally:
            self.server.video_slots.release()

    def do_POST(self):
        if self.path not in ('/arm', '/drive', '/stop', '/gimbal'):
            self.respond(404, {'error': 'not_found'})
            return
        if self.headers.get_content_type() != 'application/json':
            self.respond(415, {'error': 'expected_json'})
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 1024:
                raise ValueError('Invalid body length')
            data = json.loads(self.rfile.read(length))
            if not valid_payload(self.path, data):
                raise ValueError('Invalid payload')
        except (ValueError, OSError):
            self.respond(400, {'error': 'invalid_payload'})
            return
        self.respond(*self.server.control.execute(self.path, data))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--controller')
    parser.add_argument('--reserve-host')
    parser.add_argument('--video-source', help='Camera MJPEG URL, required for FPV movement checks')
    parser.add_argument('--bind', default='127.0.0.1')
    parser.add_argument('--port', default=8086, type=int)
    args = parser.parse_args()
    if not args.controller and not args.reserve_host:
        parser.error('provide --controller or --reserve-host')
    primary = Controller(args.controller) if args.controller else None
    reserve = ReserveController(args.reserve_host) if args.reserve_host else None
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    with ThreadingHTTPServer((args.bind, args.port), Handler) as server:
        video = VideoRelay(args.video_source) if args.video_source else None
        server.control = ControlService(primary or reserve, video)
        server.video_slots = threading.BoundedSemaphore(4)
        if video:
            video.start()
        monitor = LinkMonitor(server.control, primary, reserve) if primary else None
        if monitor:
            monitor.worker.start()
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if monitor:
                monitor.close()
            server.control.execute('/stop', {})
            if video:
                video.close()


if __name__ == '__main__':
    main()
