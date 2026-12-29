#!/usr/bin/env python3
"""Exercise upstream message builders against real ROS 2 Humble field checks.

No ROS node, DDS discovery, planner, or robot connection is created. The small
message-building methods are extracted from the production source with AST to
avoid importing torch/cvxpy and initializing the navigation core.

Run after sourcing ROS 2:
    python3 -m unittest discover -s NeuPAN/example/sw01_bench \
        -p 'test_neupan_ros_message_types.py' -v
"""

import ast
from math import cos, sin
from pathlib import Path as FilePath
from types import SimpleNamespace
import unittest

import numpy as np

try:
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PoseStamped, Quaternion, Twist
    from nav_msgs.msg import Path
    from rclpy.serialization import serialize_message
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:
    ROS_MESSAGES_AVAILABLE = False
else:
    ROS_MESSAGES_AVAILABLE = True


@unittest.skipUnless(ROS_MESSAGES_AVAILABLE, 'Source ROS 2 to test its real message types')
class MessageTypeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = FilePath(__file__).resolve().parents[2] / 'neupan/ros/neupan_ros.py'
        tree = ast.parse(source.read_text())
        core = next(n for n in tree.body if isinstance(n, ast.ClassDef)
                    and n.name == 'neupan_core')
        names = {'generate_path_msg', 'generate_twist_msg',
                 'generate_dune_points_markers_msg', 'generate_nrmp_points_markers_msg',
                 'generate_robot_marker_msg', 'yaw_to_quat'}
        methods = [n for n in core.body if isinstance(n, ast.FunctionDef)
                   and n.name in names]
        if {n.name for n in methods} != names:
            raise AssertionError('A production message builder is missing')
        extracted = ast.Module(body=[ast.ClassDef(
            name='MessageCore', bases=[], keywords=[], body=methods,
            decorator_list=[])], type_ignores=[])
        stamp = lambda: Time(sec=123, nanosec=456)
        env = dict(np=np, sin=sin, cos=cos, Path=Path, PoseStamped=PoseStamped,
                   Quaternion=Quaternion, Twist=Twist, Marker=Marker,
                   MarkerArray=MarkerArray,
                   rospy=SimpleNamespace(Time=SimpleNamespace(now=stamp),
                                         get_rostime=stamp))
        exec(compile(ast.fix_missing_locations(extracted), str(source), 'exec'), env)
        cls.Core = env['MessageCore']

    def setUp(self):
        self.core = self.Core()
        self.core.config = {'frame': {'map': 'map'},
                            'marker_size': np.float32(.04), 'marker_z': 1}
        self.core.stop = False
        self.core.arrive = False
        robot = SimpleNamespace(shape='rectangle', kinematics='diff',
                                length=np.float32(.5), width=np.float32(.4),
                                wheelbase=np.float32(.32))
        points = np.array([[1, 2], [3, 4]], dtype=np.float32)
        self.core.neupan_planner = SimpleNamespace(
            robot=robot, dune_points=points, nrmp_points=points)
        self.core.robot_state = np.array([[1], [2], [.5]], dtype=np.float32)

    def assert_serializable(self, msg):
        self.assertGreater(len(serialize_message(msg)), 0)

    def test_yaw_to_quat_accepts_integer_and_numpy_scalars(self):
        for yaw in [0, np.float32(.5), np.float64(-.5), .5]:
            with self.subTest(yaw_type=type(yaw)):
                q = self.core.yaw_to_quat(yaw)
                for value in [q.x, q.y, q.z, q.w]:
                    self.assertIs(type(value), float)
                self.assertAlmostEqual(q.x, 0.0)
                self.assertAlmostEqual(q.y, 0.0)
                self.assertAlmostEqual(q.z, sin(float(yaw) / 2))
                self.assertAlmostEqual(q.w, cos(float(yaw) / 2))
                self.assertAlmostEqual(sum(v*v for v in [q.x, q.y, q.z, q.w]), 1)
                self.assert_serializable(q)

    def test_path_accepts_integer_float32_and_float64_points(self):
        for dtype in [np.int64, np.float32, np.float64]:
            with self.subTest(dtype=dtype):
                points = [np.array([[1], [2], [0]], dtype=dtype),
                          np.array([[-3], [4], [1]], dtype=dtype)]
                msg = self.core.generate_path_msg(points)
                self.assertEqual(msg.header.frame_id, 'map')
                self.assertEqual(msg.header.stamp.sec, 123)
                self.assertEqual(len(msg.poses), 2)
                for pose, point in zip(msg.poses, points):
                    self.assertIs(type(pose.pose.position.x), float)
                    self.assertIs(type(pose.pose.position.y), float)
                    self.assertEqual(pose.pose.position.x, float(point[0, 0]))
                    self.assertEqual(pose.pose.position.y, float(point[1, 0]))
                self.assert_serializable(msg)

    def test_empty_path_remains_empty(self):
        msg = self.core.generate_path_msg([])
        self.assertEqual(len(msg.poses), 0)
        self.assert_serializable(msg)

    def test_twist_accepts_integer_float32_and_float64_velocities(self):
        for dtype in [np.int64, np.float32, np.float64]:
            with self.subTest(dtype=dtype):
                values = np.array([[1], [-1], [2]], dtype=dtype)
                msg = self.core.generate_twist_msg(values)
                self.assertIs(type(msg.linear.x), float)
                self.assertIs(type(msg.angular.z), float)
                self.assertIs(type(msg.linear.y), float)
                self.assertEqual((msg.linear.x, msg.angular.z, msg.linear.y), (1., -1., 2.))
                self.assert_serializable(msg)

    def test_none_stop_and_arrival_keep_zero_velocity(self):
        for flag in ['none', 'stop', 'arrive']:
            with self.subTest(flag=flag):
                self.core.stop = flag == 'stop'
                self.core.arrive = flag == 'arrive'
                vel = None if flag == 'none' else np.array([[.3], [.2]], dtype=np.float32)
                msg = self.core.generate_twist_msg(vel)
                self.assertEqual((msg.linear.x, msg.linear.y, msg.angular.z), (0., 0., 0.))
                self.assert_serializable(msg)

    def test_dune_markers_accept_numpy_points_and_integer_scale(self):
        self.core.config['marker_size'] = 1
        msg = self.core.generate_dune_points_markers_msg()
        self.assertEqual(len(msg.markers), 2)
        self.assertEqual(msg.markers[0].pose.position.x, 1.)
        self.assertEqual(msg.markers[0].pose.position.y, 3.)
        self.assert_serializable(msg)

    def test_nrmp_markers_accept_numpy_points_and_scale(self):
        msg = self.core.generate_nrmp_points_markers_msg()
        self.assertEqual(len(msg.markers), 2)
        self.assertEqual(msg.markers[1].pose.position.x, 2.)
        self.assertEqual(msg.markers[1].pose.position.y, 4.)
        self.assert_serializable(msg)

    def test_missing_marker_points_remain_empty(self):
        self.core.neupan_planner.dune_points = None
        self.core.neupan_planner.nrmp_points = None
        for method in [self.core.generate_dune_points_markers_msg,
                       self.core.generate_nrmp_points_markers_msg]:
            msg = method()
            self.assertEqual(len(msg.markers), 0)
            self.assert_serializable(msg)

    def test_robot_marker_accepts_numpy_state_and_dimensions(self):
        msg = self.core.generate_robot_marker_msg()
        self.assertEqual(msg.pose.position.x, 1.)
        self.assertEqual(msg.pose.position.y, 2.)
        self.assertIs(type(msg.pose.position.z), float)
        self.assertEqual(msg.pose.position.z, 0.)
        self.assertIs(type(msg.scale.x), float)
        self.assertIs(type(msg.scale.y), float)
        self.assertIs(type(msg.scale.z), float)
        self.assert_serializable(msg)

    def test_acker_marker_keeps_wheelbase_offset(self):
        self.core.neupan_planner.robot.kinematics = 'acker'
        msg = self.core.generate_robot_marker_msg()
        robot = self.core.neupan_planner.robot
        offset = (robot.length - robot.wheelbase) / 2
        theta = float(self.core.robot_state[2, 0])
        self.assertAlmostEqual(msg.pose.position.x, 1 + offset*cos(theta))
        self.assertAlmostEqual(msg.pose.position.y, 2 + offset*sin(theta))
        self.assert_serializable(msg)


if __name__ == '__main__':
    unittest.main()
