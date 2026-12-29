"""Exercise the real C++ relay with synthetic TF on isolated test topics.

Run with ROS_LOCALHOST_ONLY=1 and a test ROS_DOMAIN_ID, never the robot domain.
No velocity publishers, action clients, goals, or services are created.
"""
import os
from pathlib import Path
import subprocess
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
from ament_index_python.packages import get_package_prefix


def test_real_relay_keeps_payload_ancestors_and_does_not_refresh_stamps(tmp_path):
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') in (None, '42'):
        pytest.skip('Set localhost-only and a non-robot test ROS_DOMAIN_ID')
    binary = Path(get_package_prefix('neupan_ros')) / 'lib/neupan_ros/tf_relay_node'
    assert binary.is_file(), 'Build neupan_ros before running the integration test'
    prefix = '/test_neupan_tf_%d' % os.getpid()
    ctx = Context()
    rclpy.init(context=ctx)
    node = rclpy.create_node('tf_relay_integration_test', context=ctx, enable_rosout=False)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    dynamic_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    static_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
    dynamic = node.create_publisher(TFMessage, prefix + '/in', dynamic_qos)
    static = node.create_publisher(TFMessage, prefix + '/static', static_qos)
    received = []
    node.create_subscription(TFMessage, prefix + '/out', received.append, dynamic_qos)
    log = (tmp_path / 'relay.log').open('w')
    process = subprocess.Popen([str(binary), '--ros-args',
        '-p', 'tf_in_topic:=' + prefix + '/in', '-p', 'tf_out_topic:=' + prefix + '/out',
        '-r', '/tf_static:=' + prefix + '/static'], stdout=log, stderr=subprocess.STDOUT)

    def spin_until(predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert process.poll() is None, 'Relay terminated unexpectedly'
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError('Timed out waiting for TF relay: ' + (tmp_path / 'relay.log').read_text())

    def spin_for(duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

    def transform(parent, child, x):
        t = TransformStamped()
        t.header.frame_id = parent
        t.child_frame_id = child
        t.header.stamp.sec = 123
        t.header.stamp.nanosec = 456
        t.transform.translation.x = float(x)
        t.transform.rotation.w = 1.0
        return t

    try:
        spin_until(lambda: dynamic.get_subscription_count() and static.get_subscription_count()
                   and node.count_publishers(prefix + '/out'))
        # Static TF provides arbitrary intermediate names; it is not republished.
        static.publish(TFMessage(transforms=[transform('custom_imu', 'odin1_base_link', 0.0),
                                            transform('odin1_base_link', 'base_link', -0.27)]))
        spin_for(0.3)
        assert received == []
        wanted = [transform('odom', 'map', 1.5), transform('odom', 'custom_imu', 2.25)]
        unrelated = [transform('odom', '/d15039687/base_link', 9.0),
                     transform('d15039687/base_link', 'd15039687/joint', 10.0)]
        dynamic.publish(TFMessage(transforms=wanted + unrelated))
        spin_until(lambda: bool(received))
        assert received[0].transforms == wanted  # includes exact stamps and all pose fields
        count = len(received)
        dynamic.publish(TFMessage(transforms=unrelated))
        spin_for(0.4)
        assert len(received) == count  # no unrelated traffic and no timer heartbeat
        assert received[-1].transforms[0].header.stamp.sec == 123
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        log.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)
