"""Drive collidable Gazebo boxes through acknowledged pose-service requests."""

import json
import math
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
import yaml

from .dynamic_motion import load_trajectories


class DynamicObstacles(Node):
    """Run deterministic trajectories once navigation inputs have become ready."""

    def __init__(self):
        super().__init__('dynamic_obstacles')
        self.declare_parameter('motion_file', '')
        self.declare_parameter('enabled', True)
        with open(self.get_parameter('motion_file').value) as stream:
            self.config = yaml.safe_load(stream)
        self.trajectories = load_trajectories(self.config)
        self.enabled = bool(self.get_parameter('enabled').value)
        self.timeout = float(self.config.get('service_timeout', 2.0))
        self.startup_timeout = float(self.config.get('startup_timeout', 30.0))
        rate = float(self.config.get('update_rate', 10.0))
        if not all(math.isfinite(v) and v > 0 for v in
                   (self.timeout, self.startup_timeout, rate)):
            raise ValueError('update rate and service timeouts must be positive')
        world = self.config.get('world', 'vfh_world')
        if world != 'vfh_world':
            raise ValueError('dynamic fixtures require the vfh_world service namespace')
        self.client = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.publisher = self.create_publisher(DiagnosticArray, '/dynamic_obstacle_state', 10)
        self.subscription = self.create_subscription(
            DiagnosticArray, '/navigation_state', self.navigation_callback, 10)
        self.state = 'WAITING' if self.enabled else 'DISABLED'
        self.reason = 'waiting_for_navigation' if self.enabled else 'disabled_by_launch'
        self.activation_requested = False
        self.service_wait_started = None
        self.start_time = self.last_time = None
        self.pending, self.acknowledged, self.cycles = {}, {}, {}
        # A steady timer detects unavailable services even if the simulator clock stalls.
        self.timer = self.create_timer(
            1.0/rate, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def navigation_callback(self, message):
        """Accept the controller's readiness gate without creating a startup deadlock."""
        for status in message.status:
            if status.name != 'navigation':
                continue
            values = {entry.key: entry.value for entry in status.values}
            if (values.get('state') in ('PLANNING', 'TRACKING', 'BLOCKED') or
                    values.get('reason') == 'waiting_dynamic_obstacles'):
                self.activation_requested = True

    def fail(self, reason):
        """Latch a visible motion fault; the navigation adapter then commands zero."""
        if self.state != 'FAILED':
            self.get_logger().error(reason)
        self.state, self.reason = 'FAILED', reason

    def reset(self):
        """Clear trajectory phase and obsolete requests after a backward clock jump."""
        for future, _, _, _ in self.pending.values():
            future.cancel()
        self.pending.clear()
        self.acknowledged.clear()
        self.cycles.clear()
        self.start_time = self.service_wait_started = None
        self.activation_requested = False
        self.state, self.reason = 'WAITING', 'clock_reset'

    def tick(self):
        """Update model poses and publish service-acknowledged command evidence."""
        now = self.get_clock().now().nanoseconds/1e9
        wall = time.monotonic()
        if self.enabled and self.last_time is not None and now < self.last_time:
            self.reset()
        self.last_time = now
        if self.enabled and self.state != 'FAILED' and self.activation_requested:
            if self.service_wait_started is None:
                self.service_wait_started = wall
            if not self.client.service_is_ready():
                self.reason = 'waiting_for_pose_service'
                if (self.start_time is not None or
                        wall-self.service_wait_started > self.startup_timeout):
                    self.fail('pose_service_unavailable')
            else:
                if self.start_time is None:
                    self.start_time = now
                for trajectory in self.trajectories:
                    self.update_obstacle(trajectory, now, wall)
                    if self.state == 'FAILED':
                        break
                if self.state != 'FAILED' and len(self.acknowledged) == len(self.trajectories):
                    self.state, self.reason = 'ACTIVE', 'pose_commands_acknowledged'
        self.publish_status(now)

    def update_obstacle(self, trajectory, now, wall):
        """Keep at most one request per model and latch rejection or timeout."""
        name = trajectory.model
        pending = self.pending.get(name)
        if pending is not None:
            future, sent_wall, pose, cycle = pending
            if future.done():
                self.pending.pop(name)
                try:
                    response = future.result()
                    if response is None or not response.success:
                        self.fail(f'pose_service_rejected:{name}')
                        return
                except Exception as error:  # ROS transport failure must be diagnosed.
                    self.fail(f'pose_service_error:{name}:{error}')
                    return
                self.acknowledged[name], self.cycles[name] = pose, cycle
            elif wall-sent_wall > self.timeout:
                future.cancel()
                self.fail(f'pose_service_timeout:{name}')
                return
            else:
                return
        pose, cycle = trajectory.sample(now-self.start_time)
        request = SetEntityPose.Request()
        request.entity.name, request.entity.type = name, Entity.MODEL
        request.pose.position.x, request.pose.position.y, request.pose.position.z = pose[:3]
        request.pose.orientation.z = math.sin(pose[3]/2)
        request.pose.orientation.w = math.cos(pose[3]/2)
        self.pending[name] = self.client.call_async(request), wall, pose, cycle

    def publish_status(self, now):
        """Publish simulation-stamped diagnostics, never claiming ground-truth poses."""
        status = DiagnosticStatus(name='dynamic_obstacles', hardware_id='gazebo_pose_service')
        status.level = (DiagnosticStatus.ERROR if self.state == 'FAILED' else
                        DiagnosticStatus.OK if self.state == 'ACTIVE' else DiagnosticStatus.WARN)
        status.message = self.reason
        values = {
            'state': self.state, 'reason': self.reason, 'scenario': self.config['scenario'],
            'elapsed': max(0.0, now-self.start_time) if self.start_time is not None else 0.0,
            'poses': json.dumps(self.acknowledged, sort_keys=True),
            'cycle': json.dumps(self.cycles, sort_keys=True),
            'pose_evidence': 'service_acknowledged_commands_not_ground_truth',
        }
        status.values = [KeyValue(key=key, value=str(value)) for key, value in values.items()]
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()
        message.status = [status]
        self.publisher.publish(message)


def main(args=None):
    """Run the motion adapter with the shared simulation clock."""
    rclpy.init(args=args)
    node = DynamicObstacles()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
