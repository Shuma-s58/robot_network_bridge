import json
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from robot_network_bridge.core import GoalGate, NS, capture, request_data, validate_estimate
from robot_network_bridge.landing import LandingServer


class Tests(unittest.TestCase):
    def setUp(self):
        self.now = time.time_ns()
        self.req = request_data(json.dumps(dict(request_id='r', purpose='reference',
                                                requested_stamp_ns=self.now - 10)))
        self.result = dict(request_id='r', source_id='pc', valid=True, frame_id=2,
                           capture_stamp_ns=self.now, range_m=1., offset_px=1,
                           offset_m=.01, inference_time_s=.2)
        self.gate = GoalGate()
        self.ready = dict(state='READY', pending_goal=None, reference=[1., 0.])
        self.gate.status(self.ready, self.now)
        self.pred = dict(valid=True, frame_id='home', unit='m', source_id='landing',
                         track_id='track', prediction_id='p', observation_stamp_ns=self.now,
                         landing_stamp_ns=self.now + 1800000000, x_m=.05, y_m=-.03,
                         return_id='a', direction='inbound', vy_mps=-.4,
                         inbound_frames=5, samples=5)

    def serve(self, server):
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        threading.Thread(target=server.serve_forever, args=(.02,), daemon=True).start()
        return 'http://127.0.0.1:{}'.format(server.server_port)

    def test_capture_http(self):
        result = self.result

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self):
                self.server.payload = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
                self.send_response(200)
                self.end_headers()
                self.wfile.write(json.dumps(result).encode())

        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        url = self.serve(server)
        self.assertEqual(capture(url + '/capture', self.req, 2), result)
        self.assertEqual(server.payload, self.req)

    def test_invalid_estimate(self):
        for change in [dict(request_id='wrong'), dict(capture_stamp_ns=self.now-10),
                       dict(capture_stamp_ns=self.now+NS+1), dict(frame_id=True),
                       dict(offset_m=float('nan')), dict(range_m=-1), dict(source_id='')]:
            with self.assertRaises(ValueError):
                validate_estimate(self.req, dict(self.result, **change), self.now)

    def test_failure_preserves_source(self):
        failed = dict(request_id='r', source_id='pc', valid=False, reason='timeout')
        self.assertEqual(validate_estimate(self.req, failed, self.now), failed)

    def test_landing_http(self):
        server = LandingServer(('127.0.0.1', 0))
        url = self.serve(server) + '/landing'
        server.update(self.gate)
        with urlopen(url.replace('/landing','/ready'), timeout=2) as res:
            self.assertTrue(json.load(res)['ready'])
        with urlopen(Request(url, data=json.dumps(self.pred).encode()), timeout=2) as res:
            self.assertEqual(res.status, 202)
        self.assertEqual(server.take(), self.pred)
        self.assertIsNone(server.take())
        with self.assertRaises(HTTPError):
            urlopen(Request(url, data=b'{"valid":1}'), timeout=2)

    def next(self, **change):
        stamp = self.now + 50_000_000
        data = dict(self.pred, prediction_id='next', observation_stamp_ns=stamp, inbound_frames=6)
        data.update(change)
        return self.gate.consider(data, stamp)

    def test_one_goal(self):
        self.assertIsNone(self.gate.consider(self.pred, self.now))
        self.assertEqual(self.next(), (.05, -.03))
        self.gate.status(self.ready, self.now)
        self.assertTrue(self.gate.sent)
        self.gate.status(dict(state='WAIT_OUTBOUND_IMAGE'), self.now)
        self.assertTrue(self.gate.sent)
        self.assertIsNone(self.next())
        for state in ('OUTBOUND', 'WAIT', 'RETURN', 'WAIT_VERIFY_IMAGE'):
            self.gate.status(dict(state=state), self.now)
            self.assertFalse(self.gate.ready(self.now))
        self.gate.status(dict(self.ready, state='DONE'), self.now + 60_000_000)
        self.assertFalse(self.gate.sent)
        for i, key in enumerate(('a', 'a', 'b', 'b')):
            stamp = self.now + 70_000_000 + i*20_000_000
            data = dict(self.pred, return_id=key, prediction_id=str(i),
                        observation_stamp_ns=stamp, inbound_frames=7+i)
            self.assertEqual(self.gate.consider(data, stamp), (.05, -.03) if i == 3 else None)

    def test_invalid_predictions(self):
        for change in [dict(direction='outbound'), dict(vy_mps=-.1), dict(vy_mps=.4),
                       dict(samples=4), dict(return_id='another'), dict(inbound_frames=5),
                       dict(y_m=.01), dict(valid=False), dict(unit='cm'), dict(frame_id='camera'),
                       dict(source_id='other'), dict(prediction_id='p'), dict(track_id='other'),
                       dict(x_m=.51), dict(y_m=True), dict(x_m=10**500),
                       dict(landing_stamp_ns=self.now+NS), dict(observation_stamp_ns=self.now),
                       dict(observation_stamp_ns=self.now+NS), dict(x_m=.09)]:
            self.gate = GoalGate()
            self.gate.status(self.ready, self.now)
            self.gate.consider(self.pred, self.now)
            self.assertIsNone(self.next(**change), change)

    def test_inactive_mission(self):
        for status in [dict(self.ready, state='ABORT'), dict(self.ready, pending_goal=[0, 0]), {}]:
            self.gate.status(status, self.now)
            self.gate.consider(self.pred, self.now)
            self.assertIsNone(self.next())
        self.gate.status(self.ready, self.now-NS)
        self.gate.consider(self.pred, self.now)
        self.assertIsNone(self.next())
