import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from car_service import ControlError, ControlService, LinkMonitor, valid_payload
from car_video import VideoRelay


class Backend:
    def __init__(self):
        self.calls = []
        self.fail = False

    def request(self, path, data=None):
        self.calls.append(path)
        if self.fail and path == '/drive':
            raise ControlError('link lost')
        return {'session_id': '1234567890abcdef'}

    def stop(self):
        return self.request('/stop')


def test_service_excludes_second_arm_and_invalidates_old_session():
    backend = Backend()
    service = ControlService(backend)
    assert service.execute('/arm', {})[0] == 200
    assert service.execute('/arm', {})[0] == 409
    assert backend.calls == ['/arm']
    command = {'session_id': service.session, 'seq': 1, 'linear': 0.2, 'turn': 0}
    assert service.execute('/drive', command)[0] == 200
    assert service.execute('/stop', {})[0] == 200
    assert service.execute('/drive', command)[0] == 409
    assert backend.calls == ['/arm', '/drive', '/stop']


def test_failed_drive_requests_stop_and_clears_session():
    backend = Backend()
    service = ControlService(backend)
    service.execute('/arm', {})
    backend.fail = True
    assert service.execute('/drive', {'session_id': service.session})[0] == 502
    assert service.session is None
    assert backend.calls == ['/arm', '/drive', '/stop']


@pytest.mark.parametrize('value', [True, float('nan'), float('inf'), 181, 10**400])
def test_invalid_gimbal_values(value):
    assert not valid_payload('/gimbal', {'pan_deg': value, 'tilt_deg': 0})


def test_monitor_waits_for_primary_recovery_and_requires_rearm():
    class Primary(Backend):
        recovering = True

        def request(self, path, data=None):
            if path == '/status':
                return {'reserve_requested': self.recovering}
            return super().request(path, data)

    primary, reserve = Primary(), Backend()
    service = ControlService(primary)
    monitor = LinkMonitor(service, primary, reserve)
    service.execute('/arm', {})
    old_session = service.session
    monitor.probe()
    assert service.controller is reserve
    assert reserve.calls == ['/stop']
    assert service.execute('/drive', {'session_id': old_session})[0] == 409
    monitor.probe()
    assert service.controller is reserve
    primary.recovering = False
    monitor.probe()
    assert service.controller is primary
    assert service.session is None
    assert primary.calls[-1] == '/stop'


def test_relay_keeps_only_latest_frame_and_blocks_stale_drive():
    backend = Backend()
    relay = VideoRelay('http://unused')
    service = ControlService(backend, relay)
    assert service.execute('/arm', {}) == (409, {'error': 'video_stale'})
    relay.received(b'first')
    first_sequence, _ = relay.next_frame(-1)
    relay.received(b'second')
    relay.received(b'latest')
    assert relay.next_frame(first_sequence) == (3, b'latest')
    assert relay.next_frame(first_sequence) == (3, b'latest')
    assert service.execute('/arm', {})[0] == 200
    relay.last_frame -= 1
    assert relay.status()['fresh'] is False
    command = {'session_id': service.session}
    assert service.execute('/drive', command) == (409, {'error': 'video_stale'})
    assert backend.calls == ['/arm', '/stop']
