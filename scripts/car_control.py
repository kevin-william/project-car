"""Standard-library Raspberry client for the camera's port-82 control bridge."""
import argparse
import json
import math
import secrets
import socket
import threading
import time
import urllib.error
import urllib.request
import zlib


class ControlError(RuntimeError):
    pass


class Controller:
    def __init__(self, base_url, *, timeout=0.25, clock=time.monotonic, sleep=time.sleep):
        self.base_url = base_url.rstrip('/')
        self.timeout = timeout
        self.clock, self.sleep = clock, sleep

    def request(self, path, payload=None):
        data = None if payload is None else json.dumps(payload, allow_nan=False).encode()
        req = urllib.request.Request(self.base_url + path, data=data,
                                     headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as response:
                result = json.loads(response.read(4097))
        except (OSError, ValueError, urllib.error.HTTPError) as error:
            raise ControlError(f'{path}: {error}') from error
        if not isinstance(result, dict) or result.get('error'):
            raise ControlError(f'{path}: {result}')
        return result

    def stop(self):
        return self.request('/stop', {})

    def move(self, linear, turn, seconds, *, video_fresh=None):
        if (not all(math.isfinite(v) for v in (linear, turn, seconds)) or
                abs(linear) > 1 or abs(turn) > 1 or not 0 < seconds <= 5):
            raise ValueError('linear/turn must be in [-1,1]; seconds must be in (0,5]')
        if video_fresh is not None and not video_fresh():
            raise ControlError('No fresh video; movement not armed')
        # This one-shot call is an explicit operator action; never auto-rearm/retry.
        armed = False
        try:
            result = self.request('/arm', {})
            session = result.get('session_id')
            if (not isinstance(session, str) or len(session) != 16 or
                    any(char not in '0123456789abcdefABCDEF' for char in session) or int(session, 16) == 0):
                raise ControlError('Invalid arm response')
            armed = True
            deadline = self.clock() + seconds
            seq = 0
            while self.clock() < deadline:
                if video_fresh is not None and not video_fresh():
                    raise ControlError('Video stale; movement stopped')
                seq += 1
                next_send = self.clock() + 0.1
                self.request('/drive', {'session_id': session, 'seq': seq, 'linear': linear, 'turn': turn})
                self.sleep(max(0, min(deadline, next_send) - self.clock()))
        finally:
            # Also STOP after an uncertain ARM response: motors must remain zero,
            # and any session accepted without an ACK must be invalidated.
            try:
                self.stop()
            except ControlError:
                if armed:
                    raise ControlError('STOP not confirmed; local controller timeout remains active') from None


class ReserveController(Controller):
    def request(self, path, payload=None):
        if path == '/drive':
            command = 'drive {session_id} {seq} {linear:.17g} {turn:.17g}'.format(**payload)
        elif path == '/gimbal':
            command = 'gimbal {pan_deg:.17g} {tilt_deg:.17g}'.format(**payload)
        elif path in ('/arm', '/stop', '/status'):
            command = path[1:]
        else:
            raise ControlError(f'Unsupported reserve command: {path}')
        identifier = secrets.token_hex(4).encode()
        header = b'v1 ' + identifier + b' ' + command.encode('ascii')
        checksum = f'{zlib.crc32(header):08x}'.encode()
        try:
            with socket.create_connection((self.base_url, 82), timeout=self.timeout) as conn:
                conn.sendall(header + b' ' + checksum + b'\n')
                with conn.makefile('rb') as stream:
                    line = stream.readline(1100)
            body, received_crc = line.rstrip(b'\r\n').rsplit(b' ', 1)
            version, response_id, payload = body.split(b' ', 2)
            if (not line.endswith(b'\n') or version != b'v1' or response_id != identifier or
                    received_crc != f'{zlib.crc32(body):08x}'.encode()):
                raise ValueError('Invalid reserve response')
            result = json.loads(payload)
        except (OSError, ValueError) as error:
            raise ControlError(f'{path}: {error}') from error
        if not isinstance(result, dict) or result.get('error'):
            raise ControlError(f'{path}: {result}')
        return result


class VideoWatch:
    """Count complete received JPEG parts, not changes in scene pixels."""
    def __init__(self, url, *, max_age=0.5, read_timeout=0.5):
        self.url, self.max_age = url, max_age
        self.read_timeout = read_timeout
        self.last_frame = None
        self.error = None
        self.done = threading.Event()
        self.thread = None

    def start(self):
        self.thread = threading.Thread(target=self._read, daemon=True)
        self.thread.start()
        deadline = time.monotonic() + 3
        while not self.fresh() and self.error is None and time.monotonic() < deadline:
            self.done.wait(0.02)
        if not self.fresh():
            self.close()
            raise ControlError(f'No live MJPEG video: {self.error or "timeout"}')

    def fresh(self):
        return self.error is None and self.last_frame is not None and time.monotonic() - self.last_frame <= self.max_age

    def _read(self):
        try:
            with urllib.request.urlopen(self.url, timeout=self.read_timeout) as response:
                content_type = response.headers.get('Content-Type', '')
                if 'multipart/x-mixed-replace' not in content_type or 'boundary=' not in content_type:
                    raise ControlError('Expected multipart MJPEG')
                boundary = content_type.split('boundary=', 1)[1].split(';', 1)[0].strip().strip('"')
                if not boundary or len(boundary) > 70:
                    raise ControlError('Invalid boundary')
                expected = ('--' + boundary).encode()
                while not self.done.is_set():
                    line = response.readline(512)
                    if not line:
                        raise ControlError('Video disconnected')
                    if line.strip() != expected:
                        continue
                    size = None
                    for _ in range(16):
                        header = response.readline(512)
                        if header in (b'\r\n', b'\n'):
                            break
                        if not header or len(header) >= 512:
                            raise ControlError('Invalid MJPEG headers')
                        key, _, value = header.partition(b':')
                        if key.lower() == b'content-length':
                            size = int(value)
                    else:
                        raise ControlError('Too many MJPEG headers')
                    if size is None or not 4 <= size <= 262144:
                        raise ControlError('Invalid JPEG size')
                    jpeg = response.read(size)
                    if len(jpeg) != size or not jpeg.startswith(b'\xff\xd8') or not jpeg.endswith(b'\xff\xd9'):
                        raise ControlError('Incomplete JPEG')
                    self.received(jpeg)
        except Exception as error:
            self.error = str(error)

    def received(self, jpeg):
        self.last_frame = time.monotonic()

    def close(self):
        self.done.set()
        if self.thread:
            self.thread.join(timeout=0.75)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    transport = parser.add_mutually_exclusive_group(required=True)
    transport.add_argument('--controller', help='http://CAMERA_IP:82')
    transport.add_argument('--reserve-host', help='IP of the WROOM-32 on the reserve network')
    sub = parser.add_subparsers(dest='command', required=True)
    sub.add_parser('status')
    sub.add_parser('stop')
    sub.add_parser('heartbeat', help='Send a primary-link heartbeat every 200 ms')
    gimbal = sub.add_parser('gimbal')
    gimbal.add_argument('pan', type=float)
    gimbal.add_argument('tilt', type=float)
    move = sub.add_parser('move', help='Explicit bounded bench movement; requires configured firmware')
    move.add_argument('--linear', type=float, default=0)
    move.add_argument('--turn', type=float, default=0)
    move.add_argument('--seconds', type=float, default=0.3)
    move.add_argument('--video-source', help='Require fresh MJPEG throughout this movement (FPV)')
    args = parser.parse_args(argv)
    controller = ReserveController(args.reserve_host) if args.reserve_host else Controller(args.controller)
    video = None
    try:
        if args.command == 'status':
            print(json.dumps(controller.request('/status'), indent=2))
        elif args.command == 'stop':
            print(controller.stop())
        elif args.command == 'heartbeat':
            while True:
                next_send = time.monotonic() + 0.2
                controller.request('/heartbeat', {})
                time.sleep(max(0, next_send - time.monotonic()))
        elif args.command == 'gimbal':
            if not all(math.isfinite(v) and abs(v) <= 180 for v in (args.pan, args.tilt)):
                raise ValueError('Invalid gimbal angles')
            print(controller.request('/gimbal', {'pan_deg': args.pan, 'tilt_deg': args.tilt}))
        else:
            if args.video_source:
                video = VideoWatch(args.video_source)
                video.start()
            controller.move(args.linear, args.turn, args.seconds, video_fresh=video.fresh if video else None)
        return 0
    except (ControlError, ValueError, KeyboardInterrupt) as error:
        print(f'Control stopped: {error}')
        return 1
    finally:
        if video:
            video.close()


if __name__ == '__main__':
    raise SystemExit(main())
