"""Wire contracts and goal selection, independent of ROS."""
import json
import math
import time
from urllib.request import Request, urlopen

NS = 1_000_000_000
PURPOSES = ('reference', 'outbound', 'return', 'correction', 'verify')


def parse(raw):
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError('expected object')
    json.dumps(data, allow_nan=False)
    return data


def identifier(value):
    return isinstance(value, str) and 0 < len(value.strip()) <= 256


def number(value):
    return type(value) in (int, float) and -1e100 < value < 1e100 and math.isfinite(value)


def request_data(raw):
    data = parse(raw)
    if (not identifier(data.get('request_id')) or data.get('purpose') not in PURPOSES
            or type(data.get('requested_stamp_ns')) is not int or data['requested_stamp_ns'] <= 0):
        raise ValueError('invalid capture request')
    return data


def validate_estimate(req, data, now):
    if data.get('request_id') != req['request_id'] or not identifier(data.get('source_id')):
        raise ValueError('invalid response identity')
    if data.get('valid') is False and identifier(data.get('reason')):
        return data
    stamp = data.get('capture_stamp_ns')
    if (data.get('valid') is not True or type(stamp) is not int
            or not req['requested_stamp_ns'] < stamp <= now + NS
            or type(data.get('frame_id')) is not int or data['frame_id'] < 0
            or not all(number(data.get(k)) for k in
                       ('range_m', 'offset_px', 'offset_m', 'inference_time_s'))
            or data['range_m'] <= 0 or data['inference_time_s'] < 0):
        raise ValueError('invalid estimate')
    return data


def capture(url, req, timeout):
    post = Request(url, data=json.dumps(req).encode(), headers={'Content-Type': 'application/json'})
    with urlopen(post, timeout=timeout) as response:
        raw = response.read(1048577)
    if len(raw) > 1048576:
        raise ValueError('oversized estimate')
    return validate_estimate(req, parse(raw), time.time_ns())


class GoalGate:
    """Called only by the ROS executor. One goal per idle phase."""
    def __init__(self, radius=.5, speed=.15, delay=1.0, epsilon=.1, boundary=0., frames=3):
        if not (0 < radius <= .5 and 0 < speed <= .5 and 0 <= delay < 60):
            raise ValueError('invalid motion parameters')
        if (not number(epsilon) or epsilon <= 0 or not number(boundary)
                or type(frames) is not int or frames < 2):
            raise ValueError('invalid return parameters')
        self.epsilon, self.boundary, self.frames = epsilon, boundary, frames
        self.consumed = set()
        self.departed = False
        self.radius, self.speed, self.delay = radius, speed, delay
        self.state = None
        self.updated = self.idle_since = 0
        self.sent = False
        self.previous = None
        self.source = None
        self.last_stamp = 0

    def status(self, data, now):
        state = data.get('state')
        if self.sent and state in ('WAIT_OUTBOUND_IMAGE', 'OUTBOUND', 'WAIT',
                                   'WAIT_RETURN_IMAGE', 'RETURN', 'VERIFY_SETTLE', 'WAIT_VERIFY_IMAGE'):
            self.departed = True
        if (state not in ('READY', 'DONE') or data.get('pending_goal', True) is not None
                or data.get('reference') is None):
            state = None
        if state == 'DONE' and self.departed:
            self.sent = self.departed = False
        if state != self.state or now - self.updated > NS // 2:
            self.idle_since = now
            self.previous = None
        self.state, self.updated = state, now

    def ready(self, now):
        return not self.sent and self.state is not None and 0 <= now - self.updated <= NS // 2

    def consider(self, data, now):
        previous, self.previous = self.previous, None
        if not self.ready(now):
            return None
        if (data.get('valid') is not True or data.get('frame_id') != 'home'
                or data.get('unit') != 'm' or not all(identifier(data.get(k)) for k in
                    ('track_id', 'prediction_id', 'source_id', 'return_id'))):
            return None
        if (data['return_id'] in self.consumed or data.get('direction') != 'inbound'
                or not number(data.get('vy_mps')) or data['vy_mps'] >= -self.epsilon
                or type(data.get('inbound_frames')) is not int or data['inbound_frames'] < self.frames
                or type(data.get('samples')) is not int or not 5 <= data['samples'] <= data['inbound_frames']):
            return None
        stamp, landing = data.get('observation_stamp_ns'), data.get('landing_stamp_ns')
        if (type(stamp) is not int or type(landing) is not int or stamp < self.idle_since or stamp <= self.last_stamp
                or not 0 <= now - stamp <= NS // 4 or not now < landing <= stamp + 2 * NS):
            return None
        x, y = data.get('x_m'), data.get('y_m')
        if not number(x) or not number(y) or y >= self.boundary:
            return None
        distance = math.hypot(x, y)
        if (distance > self.radius or landing - now < NS * (self.delay + distance / self.speed)
                or self.source not in (None, data['source_id'])):
            return None
        self.source = data['source_id']
        self.last_stamp = stamp
        self.previous = data
        if (not previous or previous['return_id'] != data['return_id']
                or previous['inbound_frames'] >= data['inbound_frames']
                or previous['track_id'] != data['track_id']
                or previous['prediction_id'] == data['prediction_id']
                or stamp - previous['observation_stamp_ns'] > 150_000_000
                or abs(landing - previous['landing_stamp_ns']) > 100_000_000
                or math.hypot(x - previous['x_m'], y - previous['y_m']) > .03):
            return None
        self.consumed.add(data['return_id'])
        self.sent = True
        return x, y
