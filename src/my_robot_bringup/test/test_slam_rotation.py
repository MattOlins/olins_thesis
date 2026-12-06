"""Exercise the installed SLAM node on partial-FOV scans during a pure turn."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import pytest
import yaml

try:
    from ament_index_python.packages import get_package_prefix, PackageNotFoundError
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from lifecycle_msgs.srv import ChangeState
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
except ImportError:
    pytest.skip('ROS Python modules unavailable', allow_module_level=True)


ROOT = Path(__file__).resolve().parents[1]


def test_angular_search_grids_include_zero_correction():
    """Prevent angular discretization from biasing even perfect odometry."""
    source = yaml.safe_load((ROOT/'config/mapper_params_online_async.yaml').read_text())
    parameters = source['slam_toolbox']['ros__parameters']
    coarse_offset = parameters['coarse_search_angle_offset']
    coarse_step = parameters['coarse_angle_resolution']
    # Karto uses fine_search_angle_offset as the fine search STEP, despite its name.
    fine_step = parameters['fine_search_angle_offset']
    for value in (coarse_offset, coarse_step, fine_step):
        assert math.isfinite(value) and value > 0
    for name, intervals in (
            ('coarse', coarse_offset/coarse_step),
            ('fine', (coarse_step/2)/fine_step)):
        assert math.isclose(intervals, round(intervals), rel_tol=0, abs_tol=1e-7), (
            f'{name} angular search omits zero correction: half-window contains '
            f'{intervals} steps instead of an integer number.')


def ray_box(origin, direction, bounds):
    """Return the first positive ray intersection with an axis-aligned box."""
    enter, leave = -math.inf, math.inf
    for point, delta, low, high in zip(origin, direction, bounds[:2], bounds[2:]):
        if abs(delta) < 1e-12:
            if not low <= point <= high:
                return math.inf
            continue
        first, second = (low-point)/delta, (high-point)/delta
        enter, leave = max(enter, min(first, second)), min(leave, max(first, second))
    if enter > leave or leave <= 0:
        return math.inf
    return enter if enter > 0 else leave


def synthetic_scan(stamp, frame, yaw):
    """Raycast a 120-degree LiDAR in an asymmetric room with two box features."""
    scan = LaserScan()
    scan.header.stamp, scan.header.frame_id = stamp, frame
    scan.angle_min, scan.angle_max = -math.pi/3, math.pi/3
    scan.angle_increment = (scan.angle_max-scan.angle_min)/719
    scan.range_min, scan.range_max = .1, 10.
    origin = .111125*math.cos(yaw), .111125*math.sin(yaw)
    boxes = [(-3., -2., 5., 4.), (1.5, .7, 2.2, 1.8), (-1., 2.4, -.3, 3.1)]
    readings = []
    for index in range(720):
        angle = yaw+scan.angle_min+index*scan.angle_increment
        direction = math.cos(angle), math.sin(angle)
        distance = min(ray_box(origin, direction, box) for box in boxes)
        readings.append(distance if scan.range_min <= distance <= scan.range_max else math.inf)
    scan.ranges = readings
    return scan


def stop_child(process):
    """Bound cleanup to the subprocess started by this test."""
    for action in (lambda: process.send_signal(signal.SIGINT), process.terminate, process.kill):
        if process.poll() is not None:
            return
        action()
        try:
            process.wait(timeout=3)
            return
        except subprocess.TimeoutExpired:
            continue


def test_slam_accepts_rotating_scans_without_translation(tmp_path):
    """Catch translation-only scan filtering by observing actual accepted poses."""
    try:
        executable = (Path(get_package_prefix('slam_toolbox')) /
                      'lib/slam_toolbox/async_slam_toolbox_node')
    except PackageNotFoundError:
        pytest.skip('slam_toolbox executable unavailable')
    if not executable.is_file():
        pytest.skip('slam_toolbox executable unavailable')

    token = uuid.uuid4().hex[:10]
    namespace = 'slam_rotation_'+token
    domain = 200+int(token[:2], 16) % 20
    odom_frame, base_frame, laser_frame = [
        namespace+'/'+name for name in ('odom', 'base', 'lidar')]
    source = yaml.safe_load((ROOT/'config/mapper_params_online_async.yaml').read_text())
    parameters = dict(source['slam_toolbox']['ros__parameters'])
    # Only test isolation and clock transport differ from the production profile.
    # In particular, retain its movement gates and scan/loop matching settings.
    parameters.update(use_sim_time=False, odom_frame=odom_frame, base_frame=base_frame,
                      map_frame=namespace+'/map', map_name='/'+namespace+'/map',
                      scan_topic='/'+namespace+'/scan')
    config = tmp_path/'rotation.yaml'
    config.write_text(yaml.safe_dump({
        '/'+namespace+'/slam_toolbox': {'ros__parameters': parameters}}))
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain), ROS_LOG_DIR=str(tmp_path/'ros'))

    context = Context()
    rclpy.init(context=context, domain_id=domain)
    node = Node('rotation_observer', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    publisher = node.create_publisher(LaserScan, '/'+namespace+'/scan', qos_profile_sensor_data)
    dynamic = TransformBroadcaster(node)
    static = StaticTransformBroadcaster(node)
    mount = TransformStamped()
    mount.header.frame_id, mount.child_frame_id = base_frame, laser_frame
    mount.transform.translation.x, mount.transform.translation.z = .111125, .239
    mount.transform.rotation.w = 1.
    static.sendTransform(mount)
    poses = []
    subscription = node.create_subscription(
        PoseWithCovarianceStamped, '/'+namespace+'/pose', poses.append, 20)
    client = node.create_client(ChangeState, '/'+namespace+'/slam_toolbox/change_state')
    process = None
    log_path = tmp_path/'slam.log'
    try:
        with log_path.open('w') as output:
            process = subprocess.Popen([
                str(executable), '--ros-args', '-r', '__ns:=/'+namespace,
                '--params-file', str(config),
            ], env=environment, stdout=output, stderr=subprocess.STDOUT)
            assert client.wait_for_service(timeout_sec=8.), log_path.read_text()
            for transition in (1, 3):  # Configure, then activate the lifecycle node.
                request = ChangeState.Request()
                request.transition.id = transition
                future = client.call_async(request)
                executor.spin_until_future_complete(future, timeout_sec=8.)
                assert future.done() and future.result().success, log_path.read_text()

            discovery_deadline = time.monotonic()+5.
            while (publisher.get_subscription_count() == 0 and
                   time.monotonic() < discovery_deadline):
                executor.spin_once(timeout_sec=.05)
            assert publisher.get_subscription_count(), log_path.read_text()

            started = time.monotonic()
            next_scan = 0.
            while time.monotonic()-started < 4.:
                elapsed = time.monotonic()-started
                yaw = max(0., elapsed-.5)*.45
                transform = TransformStamped()
                transform.header.stamp = node.get_clock().now().to_msg()
                transform.header.frame_id, transform.child_frame_id = odom_frame, base_frame
                transform.transform.rotation.z = math.sin(yaw/2)
                transform.transform.rotation.w = math.cos(yaw/2)
                # Translation remains exactly zero throughout the regression.
                dynamic.sendTransform(transform)
                if elapsed >= next_scan:
                    publisher.publish(synthetic_scan(transform.header.stamp, laser_frame, yaw))
                    next_scan = elapsed+.1
                executor.spin_once(timeout_sec=.02)
                assert process.poll() is None, log_path.read_text()

            deadline = time.monotonic()+1.
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.05)

            stamps = [pose.header.stamp.sec+pose.header.stamp.nanosec/1e9 for pose in poses]
            assert len(set(stamps)) >= 5, (
                f'Only {len(set(stamps))} accepted scans during a pure turn. '
                'Check check_min_dist_and_heading_precisely and the heading threshold.\n'
                + log_path.read_text()[-3000:])
            assert max(stamps)-min(stamps) > 1., 'Accepted scans did not span the rotation.'
    finally:
        if process is not None:
            stop_child(process)
        executor.shutdown(timeout_sec=1.)
        node.destroy_subscription(subscription)
        node.destroy_node()
        if context.ok():
            context.shutdown()
