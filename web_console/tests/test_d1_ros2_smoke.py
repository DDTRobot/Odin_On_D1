"""Loopback/domain-232 HTTP→ROS 2 smoke test with a FAKE chassis gate.

Never launches navigation, user_command_node, a robot driver, tmux panes or a recorder.
"""
import json
import math
import os
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from urllib.request import Request, urlopen

import pytest


def test_d1_http_to_fake_ros_gate_map_mission_and_manual_velocity(monkeypatch):
    rclpy = pytest.importorskip('rclpy')
    pytest.importorskip('nav_interfaces')
    import tf2_ros
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Path as RosPath
    from nav_interfaces.msg import MissionStatus
    from nav_interfaces.srv import StartMission
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Bool, Header
    from std_srvs.srv import SetBool, Trigger

    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '232')
    suffix = str(os.getpid())
    namespace = 'd1_web_fake_' + suffix
    prefix = '/web_smoke_' + suffix
    ctx = Context()
    rclpy.init(context=ctx, domain_id=232)
    node = rclpy.create_node('fake_web_peripherals_' + suffix, context=ctx)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    state_pub = node.create_publisher(Bool, '/' + namespace + '/user_command_node/motion_enabled', latched)
    map_pub = node.create_publisher(OccupancyGrid, prefix + '/map', latched)
    cloud_pub = node.create_publisher(PointCloud2, prefix + '/cloud', 1)
    global_pub = node.create_publisher(RosPath, '/waypoint_mission/global_path_vis', latched)
    tracking_pub = node.create_publisher(RosPath, '/neupan_initial_path', 1)
    local_pub = node.create_publisher(RosPath, '/neupan_plan', 1)
    mission_pub = node.create_publisher(MissionStatus, '/waypoint_manager/status', latched)

    def path_in(frame, points):
        msg = RosPath()
        msg.header.frame_id = frame
        for x, y in points:
            pose = PoseStamped()
            pose.header.frame_id = frame
            pose.pose.position.x, pose.pose.position.y = x, y
            msg.poses.append(pose)
        return msg

    gates, missions, velocities = [], [], []
    def gate(req, res):
        gates.append(req.data)
        state_pub.publish(Bool(data=req.data))
        res.success, res.message = True, 'FAKE gate only'
        return res
    def mission(req, res):
        missions.append([(p.x, p.y) for p in req.waypoints])
        res.success, res.message, res.mission_id = True, 'FAKE mission', 'fake-1'
        return res
    def trigger(req, res):
        res.success, res.message = True, 'FAKE paused/resumed'
        return res
    node.create_service(SetBool, '/' + namespace + '/user_command_node/enable', gate)
    node.create_service(StartMission, '/waypoint_manager/start_mission', mission)
    node.create_service(Trigger, '/waypoint_manager/pause', trigger)
    node.create_service(Trigger, '/waypoint_manager/resume', trigger)
    node.create_subscription(Twist, prefix + '/cmd_vel', lambda m: velocities.append(
        (m.linear.x, m.linear.y, m.angular.z)), 10)
    tf = tf2_ros.StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id, transform.child_frame_id = 'web_fake_map_' + suffix, 'web_fake_base_' + suffix
    transform.transform.translation.x, transform.transform.translation.y = 3., 4.
    transform.transform.rotation.z = transform.transform.rotation.w = math.sqrt(.5)
    tf.sendTransform(transform)
    grid = OccupancyGrid()
    grid.header.frame_id = transform.header.frame_id
    grid.info.width, grid.info.height, grid.info.resolution = 2, 2, .1
    grid.info.origin.orientation.w = 1.
    grid.data = [0, 100, -1, 0]
    map_pub.publish(grid)
    state_pub.publish(Bool(data=False))
    global_points = [[0., 0.], [5., 2.]]
    global_pub.publish(path_in(transform.header.frame_id, global_points))
    executor = MultiThreadedExecutor(num_threads=2, context=ctx)
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    base = 'http://127.0.0.1:' + str(port)
    root = Path(__file__).resolve().parents[2]
    output = tempfile.TemporaryFile(mode='w+')
    proc = None
    def http(path, payload=None):
        req = Request(base + path, data=json.dumps(payload).encode() if payload is not None else None,
                      headers={'Content-Type': 'application/json'})
        with urlopen(req, timeout=5) as res:
            return json.load(res)
    def wait_for(fn, timeout=15):
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            try:
                last = fn()
                if last:
                    return last
            except (OSError, ValueError):
                pass
            if proc is not None and proc.poll() is not None:
                output.seek(0)
                pytest.fail('Web console exited: ' + output.read())
            time.sleep(.05)
        output.seek(0)
        pytest.fail('Smoke condition timed out: ' + str(last) + '\n' + output.read())
    try:
        proc = subprocess.Popen([sys.executable, '-m', 'web_console.run', '--robot', 'd1',
            '--ros-version', '2', '--host', '127.0.0.1', '--port', str(port), '--no-tls',
            '--chassis-namespace', namespace, '--map-topic', prefix + '/map',
            '--cloud-topic', prefix + '/cloud', '--height-frame', transform.child_frame_id,
            '--cmd-vel-topic', prefix + '/cmd_vel', '--odom-topic', prefix + '/odom',
            '--map-frame', transform.header.frame_id, '--base-frame', transform.child_frame_id],
            cwd=root, env={**os.environ, 'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': '232'},
            stdout=output, stderr=subprocess.STDOUT)
        state = wait_for(lambda: (s if (s := http('/api/state'))['map'] is not None
                                  and s['pose'] is not None and s['control']['chassis_enabled'] is False else None))
        assert state['runtime']['namespace'] == namespace
        assert state['pose']['x'] == pytest.approx(3.)
        # The initial route was published before the Web process existed.
        wait_for(lambda: (http('/api/state')['paths']['global'] or {}).get('points') == global_points)
        wait_for(lambda: tracking_pub.get_subscription_count() and local_pub.get_subscription_count()
                 and mission_pub.get_subscription_count())
        mission_pub.publish(MissionStatus(state='NAVIGATING'))
        tracking_points = [[3., 4.], [5., 3.]]
        tracking_pub.publish(path_in(transform.header.frame_id, tracking_points))
        local_pub.publish(path_in(transform.child_frame_id, [(0., 0.), (2., 1.)]))
        paths = wait_for(lambda: (p if (p := http('/api/state')['paths'])['tracking'] and p['local'] else None))
        assert paths['tracking']['points'] == tracking_points
        assert paths['local']['points'][0] == pytest.approx([3., 4.])
        assert paths['local']['points'][1] == pytest.approx([2., 6.])
        new_tracking = [[3., 4.], [4., 6.]]
        tracking_pub.publish(path_in(transform.header.frame_id, new_tracking))
        wait_for(lambda: (http('/api/state')['paths']['tracking'] or {}).get('points') == new_tracking)
        wait_for(lambda: (p := http('/api/state')['paths'])['global'] and not p['tracking'] and not p['local'])
        mission_pub.publish(MissionStatus(state='COMPLETED'))
        wait_for(lambda: not any(http('/api/state')['paths'].values()))
        with urlopen(base + '/api/map.png', timeout=5) as response:
            assert response.read().startswith(b'\x89PNG')
        assert http('/api/nav/command', {'action': 'release_emergency_stop'})['ok']
        wait_for(lambda: http('/api/state')['control']['chassis_enabled'] is True)
        assert http('/api/teleop/control', {'active': True})['ok']
        assert http('/api/teleop/cmd_vel', {'vx': .12, 'vy': -.08, 'vyaw': .2})['ok']
        wait_for(lambda: (.12, -.08, .2) in velocities)
        assert http('/api/teleop/control', {'active': False})['ok']
        result = http('/api/mission/start', {'waypoints': [{'x': 1., 'y': 2.}]})
        assert result['ok'] and result['mission_id'] == 'fake-1'
        assert missions == [[(1., 2.)]]
        assert http('/api/nav/command', {'action': 'emergency_stop'})['ok']
        wait_for(lambda: http('/api/state')['control']['chassis_enabled'] is False)
        assert gates == [True, False]
        assert not http('/api/nav/command', {'action': 'resume'})['ok']

        assert http('/api/map/mapping', {'enabled': True})['ok']
        wait_for(lambda: cloud_pub.get_subscription_count())
        cloud_header = Header()
        cloud_header.frame_id = transform.child_frame_id

        def observe_live_map():
            cloud_header.stamp = node.get_clock().now().to_msg()
            cloud_pub.publish(point_cloud2.create_cloud_xyz32(
                cloud_header, [[2.0, 0.0, 0.0], [2.0, 1.0, 0.0]]))
            current = http('/api/state')
            return current if current['mapping']['has_map'] and current['map']['source'] == 'live' else None

        live_state = wait_for(observe_live_map)
        assert live_state['map_sources']['selected'] == 'live'
        assert live_state['mapping']['points_used'] > 0
        with urlopen(base + '/api/map.png?source=live', timeout=5) as response:
            assert response.read().startswith(b'\x89PNG')
    finally:
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
        output.close()
        executor.shutdown(timeout_sec=2)
        spin.join(timeout=3)
        node.destroy_node()
        if ctx.ok():
            rclpy.shutdown(context=ctx)
