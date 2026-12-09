import importlib.util
import io
import json
from pathlib import Path
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

spec = importlib.util.spec_from_file_location('car_control', Path(__file__).resolve().parents[1] / 'scripts/car_control.py')
car = importlib.util.module_from_spec(spec)
spec.loader.exec_module(car)


class Clock:
    def __init__(self):
        self.now = 0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def client_fixture():
    clock = Clock()
    client = car.Controller('http://controller:82', clock=clock, sleep=clock.sleep)
    calls = []

    def request(path, payload=None):
        calls.append((path, payload, clock()))
        return {'session_id': '0123456789abcdef', 'ok': True}

    client.request = request
    return client, clock, calls


def test_bounded_move_renews_and_stops():
    client, clock, calls = client_fixture()
    client.move(0.3, -0.2, 0.31)
    assert [c[0] for c in calls] == ['/arm', '/drive', '/drive', '/drive', '/drive', '/stop']
    assert [c[1]['seq'] for c in calls if c[0] == '/drive'] == [1, 2, 3, 4]
    assert all(c[1]['linear'] == 0.3 and c[1]['turn'] == -0.2 for c in calls if c[0] == '/drive')
    assert clock() == pytest.approx(0.31)
    assert [c[2] for c in calls if c[0] == '/drive'] == pytest.approx([0, 0.1, 0.2, 0.3])


@pytest.mark.parametrize('values', [(2, 0, 1), (0, -2, 1), (0, 0, 0), (0, 0, 6), (float('nan'), 0, 1)])
def test_invalid_move_never_arms(values):
    client, _, calls = client_fixture()
    with pytest.raises(ValueError):
        client.move(*values)
    assert calls == []


def test_stale_video_blocks_arm_and_stops_renewals():
    client, clock, calls = client_fixture()
    with pytest.raises(car.ControlError, match='No fresh video'):
        client.move(1, 0, 1, video_fresh=lambda: False)
    assert calls == []
    with pytest.raises(car.ControlError, match='Video stale'):
        client.move(1, 0, 1, video_fresh=lambda: clock() < 0.15)
    assert [c[0] for c in calls] == ['/arm', '/drive', '/drive', '/stop']


@pytest.mark.parametrize('failure', [car.ControlError('lost connection'), KeyboardInterrupt()])
def test_failure_stops_without_retrying_or_rearming(failure):
    client, _, calls = client_fixture()
    request = client.request

    def failing(path, payload=None):
        result = request(path, payload)
        if path == '/drive':
            raise failure
        return result

    client.request = failing
    with pytest.raises(type(failure)):
        client.move(1, 0, 1)
    assert [c[0] for c in calls] == ['/arm', '/drive', '/stop']


def test_uncertain_arm_and_stop_failure_reported():
    client, _, calls = client_fixture()

    def uncertain(path, payload=None):
        calls.append(path)
        raise car.ControlError('timeout')

    client.request = uncertain
    with pytest.raises(car.ControlError, match='timeout'):
        client.move(1, 0, 1)
    assert calls == ['/arm', '/stop']


def test_real_http_contract_and_error_stop():
    calls = []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            payload = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            calls.append((self.path, payload))
            body = {'session_id': '0123456789abcdef', 'ok': True}
            self.send_response(409 if self.path == '/drive' else 200)
            self.end_headers()
            self.wfile.write(json.dumps(body).encode())

        def log_message(self, *_):
            pass

    with ThreadingHTTPServer(('127.0.0.1', 0), Handler) as server:
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        client = car.Controller(f'http://127.0.0.1:{server.server_port}')
        try:
            with pytest.raises(car.ControlError):
                client.move(0.2, 0, 0.3)
        finally:
            server.shutdown()
            thread.join()
    assert [c[0] for c in calls] == ['/arm', '/drive', '/stop']
    assert calls[1][1] == {'session_id': '0123456789abcdef', 'seq': 1, 'linear': 0.2, 'turn': 0}


def test_video_only_accepts_complete_parts(monkeypatch):
    class Response(io.BytesIO):
        headers = {'Content-Type': 'multipart/x-mixed-replace; boundary=frame'}

    for jpeg, valid in [(b'\xff\xd8\xff\xd9', True), (b'notjpeg', False)]:
        response = Response(b'--frame\r\nContent-Length: ' + str(len(jpeg)).encode() + b'\r\n\r\n' + jpeg)
        monkeypatch.setattr(car.urllib.request, 'urlopen', lambda *a, **k: response)
        watch = car.VideoWatch('http://video')
        watch._read()
        assert (watch.last_frame is not None) == valid
        assert not watch.fresh()  # EOF is failure even if the last image was valid.


def test_video_age_is_receipt_time(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(car.time, 'monotonic', clock)
    watch = car.VideoWatch('http://video')
    watch.last_frame = 0
    assert watch.fresh()
    clock.now = 0.501
    assert not watch.fresh()


def test_reserve_checks_response_crc_and_correlation(monkeypatch):
    monkeypatch.setattr(car.secrets, 'token_hex', lambda _: '01234567')

    class Connection:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            pass

        def sendall(self, data):
            body, checksum = data.rstrip().rsplit(b' ', 1)
            assert body == b'v1 01234567 status'
            assert checksum == f'{car.zlib.crc32(body):08x}'.encode()

        def makefile(self, _):
            return io.BytesIO(response)

    monkeypatch.setattr(car.socket, 'create_connection', lambda *_args, **_kwargs: Connection())
    client = car.ReserveController('127.0.0.1')
    for identifier, valid_crc, accepted in [('01234567', True, True), ('01234568', True, False),
                                             ('01234567', False, False)]:
        body = f'v1 {identifier} {{"armed":false}}'.encode()
        crc = car.zlib.crc32(body) ^ (not valid_crc)
        response = body + f' {crc:08x}\n'.encode()
        if accepted:
            assert client.request('/status') == {'armed': False}
        else:
            with pytest.raises(car.ControlError, match='Invalid reserve response'):
                client.request('/status')
