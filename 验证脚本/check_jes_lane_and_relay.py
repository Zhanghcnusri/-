import http.client
import json
import math
from pathlib import Path
import sys
import threading

sdk = Path(__file__).resolve().parents[1] / '真机SDK'
sys.path[:0] = [str(sdk / '动捕控制中心'), str(sdk / 'R550_点击控制')]
import field_navigation as nav
import jes_course as course
from field_route import within, wrap
from navigation_relay import NavigationRelay


def build(body, start, heading, target, peer):
    calibration = {'bounds': ((0., 0.), (4.38, 3.72)), 'body': body,
                   'transform': ((0., 0.), ((1., 0.), (0., 1.)), 0.), 'heading': 0.}
    peer_id = course.PEER_BODY[body]
    data = {'target': list(target), 'speed': .2, 'supervised': True, 'jes_trial': True,
            'pose': {'frame': 1, 'position': [*start, 0.],
                     'quaternion': [0., 0., math.sin(heading/2), math.cos(heading/2)],
                     'age': .01, 'clock': .98, 'body': body},
            'peers': [{'id': peer_id, 'xy': list(peer), 'valid': True}]}
    return nav.Navigation(data, 1., calibration)


def simulate(body, start, yaw, target, peer):
    motion = build(body, start, yaw, target, peer)
    bounds = course.planning_bounds(body, start)
    assert all(within(bounds, point) for leg in motion.route for point in leg.points)
    position = start
    linear, angular = 0., 0.
    dt = .025
    for step in range(1, int(motion.duration/dt)+1):
        now = 1.+step*dt
        motion.pose = (step+1, now-.06, position, yaw)
        command, reason, arrived = motion.command(now, abs(linear)<.018 and abs(angular)<.025)
        if reason:
            assert arrived, (body, start, target, position, reason)
            assert math.dist(target, position) <= nav.POSITION_TOL
            return
        linear += .25*(command[0]-linear)
        angular += .25*(command[1]-angular)
        yaw = wrap(yaw+angular*dt)
        position = (position[0]+linear*math.cos(yaw)*dt,
                    position[1]+linear*math.sin(yaw)*dt)
        assert within(course.LANES[body], position), (body, start, target, position)
    raise AssertionError((body, start, target, 'duration', position, motion.duration))


plans = 0
for body, peer in [(13, (3.08, 1.56)), (17, (1.30, 1.56))]:
    stations = course.checkpoints(body)
    for start in stations:
        for target in stations:
            if target == start:
                continue
            for heading in [0., math.pi/2, math.pi, -math.pi/2]:
                simulate(body, start, heading, target, peer)
                plans += 1
simulate(13, (1.77, 1.79), math.radians(11.4), course.checkpoints(13)[2], (2.624, 1.854))
simulate(17, (2.624, 1.854), math.radians(171.7), course.checkpoints(17)[2], (1.77, 1.79))
print(f'PASS: {plans} station transitions and both near-edge poses from the screenshot, within both lanes.')


class Reply:
    def __init__(self, value=None):
        self.value = value
        self.status = 101 if value is None else 200

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        pass

    def getheader(self, name):
        return 'r550-mocap'

    def read(self):
        return b'' if self.value is None else json.dumps(self.value).encode()


class SimulatedStream:
    def __init__(self, closing, status):
        self.closing = closing
        self.status = status
        self.sock = self
        self.streams = 0
        self.requests = []
        self.frames = []

    def request(self, method, path, **kwargs):
        self.requests.append((method, path))
        if path == '/api/nav-stream':
            self.streams += 1
        self.path = path

    def getresponse(self):
        return Reply(self.status if self.path == '/api/status' else None)

    def settimeout(self, value):
        pass

    def setsockopt(self, *args):
        pass

    def close(self):
        pass

    def sendall(self, raw):
        if self.streams == 1 and self.frames:
            raise ConnectionResetError('injected drop')
        self.frames.append(json.loads(raw))
        if self.streams == 2:
            self.closing.set()


for status in ({'action_id': 9, 'phase': 'MOVING'}, {'action_id': 10, 'phase': 'MOVING'},
               {'action_id': 9, 'phase': 'IDLE'}):
    closing = threading.Event()
    relay = NavigationRelay('http://127.0.0.1:18876', {'rigid_body_id': 13, 'token': 'mock'}, '31212', closing)
    fake = SimulatedStream(closing, status)
    relay.vehicle = fake
    frames = iter(range(50, 60))
    relay.sample = lambda: {'frame': next(frames)}
    relay.follow(9)
    expected = 2 if status == {'action_id': 9, 'phase': 'MOVING'} else 1
    assert fake.streams == expected
    assert [f['action'] for f in fake.frames] == [9]*expected
    assert [f['frame'] for f in fake.frames] == ([50, 52] if expected == 2 else [50])
    assert all(path != '/api/navigate' for _, path in fake.requests)
    relay.close()
print('PASS: injected stream reset reconnects only to the same active action with a newer frame, no movement command replay.')
