import json
from ipaddress import IPv4Address
from pathlib import Path
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import String

from .core import GoalGate, capture, parse, request_data
from .landing import LandingServer


class Bridge(Node):
    def __init__(self):
        super().__init__('robot_network_bridge')
        path = Path.home() / '.config' / 'robot_network.json'
        jetson = florence = '127.0.0.1'
        if path.exists():
            network = parse(path.read_text())
            jetson = str(IPv4Address(network['jetson_ip']))
            florence = str(IPv4Address(network['florence_ip']))
        defaults = dict(capture_url=f'http://{florence}:8000/capture', timeout_s=18.0,
                        bind_host=jetson, port=8100, publish_goals=True,
                        radius_m=.5, speed_mps=.15, delay_s=1.0,
                        epsilon_mps=.1, home_boundary_y_m=0., direction_frames=3)
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.url, self.timeout = p['capture_url'], p['timeout_s']
        if not 0 < self.timeout < 30:
            raise ValueError('timeout_s must be between 0 and 30')
        self.gate = GoalGate(p['radius_m'], p['speed_mps'], p['delay_s'],
                             p['epsilon_mps'], p['home_boundary_y_m'], p['direction_frames'])
        self.estimates = self.create_publisher(String, '/florence2/estimate', 10)
        self.goals = (self.create_publisher(PoseStamped, '/goal_pose', 10)
                      if p['publish_goals'] else None)
        self.create_subscription(String, '/florence2/capture_request', self.request, 10)
        self.create_subscription(String, '/mission/state', self.status, 1)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.server = LandingServer((p['bind_host'], p['port']))
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.create_timer(.02, self.poll)
        self.get_logger().info('Landing HTTP {} | publish_goals={}'.format(
            self.server.server_address, p['publish_goals']))

    def status(self, msg):
        try:
            state = parse(msg.data)
        except (ValueError, RecursionError):
            state = {}
        self.gate.status(state, time.time_ns())
        self.server.update(self.gate)

    def request(self, msg):
        try:
            req = request_data(msg.data)
        except (ValueError, RecursionError) as error:
            self.get_logger().warning(str(error))
            return
        # Mission resends every second. Never enqueue a backlog of expired requests.
        if self.job is None:
            self.job = self.pool.submit(capture, self.url, req, self.timeout)

    def poll(self):
        if self.job is not None and self.job.done():
            job, self.job = self.job, None
            try:
                data = job.result()
            except Exception as error:
                self.get_logger().warning('Capture failed, awaiting resend: {}'.format(error))
            else:
                self.estimates.publish(String(data=json.dumps(data, allow_nan=False)))
        data = self.server.take()
        if data is None:
            return
        goal = self.gate.consider(data, time.time_ns())
        if goal is None:
            return
        if self.goals is None:
            self.get_logger().info('Dry run, home goal in metres: {}'.format(goal))
            self.gate.sent = False
            self.gate.previous = None
            return
        pose = PoseStamped()
        pose.header.frame_id = 'home'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = map(float, goal)
        pose.pose.orientation.w = 1.0
        self.server.update(self.gate)
        self.goals.publish(pose)

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
        self.pool.shutdown(wait=False)
        self.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Bridge()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
        if rclpy.ok():
            rclpy.shutdown()
