"""ROS 2 adapter: wires map, pose, paths, mission, safety and camera to MonitorStateHub."""

import signal
import subprocess
import threading
import time
from array import array
from functools import partial

from web_console.core import LIVE_PATH_MAX_AGE_SEC, yaw_from_quaternion
from web_console.live_grid import filter_points, transform_points, transform_to_matrix

MAP_SERVER_GET_MAP = "/map_server/map"
TRIGGER_SERVICES = (
    "/waypoint_manager/pause", "/waypoint_manager/resume", "/waypoint_manager/cancel",
    "/waypoint_manager/skip", "/waypoint_manager/return_home", "/waypoint_manager/reset",
    "/waypoint/goal/skip", "/waypoint/goal/reset",
)
START_MISSION_SERVICE = "/waypoint_manager/start_mission"
PATH_TOPICS = {
    "global": "/waypoint_mission/global_path_vis",
    "tracking": "/neupan_initial_path",
    "local": "/neupan_plan",
}


def _path_xy(poses, transform=None):
    if transform is None:
        return [(p.pose.position.x, p.pose.position.y) for p in poses]
    t, q = transform.translation, transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    # Only the first two rows of the rotation matrix are needed for map XY.
    xx, xy, xz = 1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)
    yx, yy, yz = 2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)
    return [(t.x + xx*p.x + xy*p.y + xz*p.z, t.y + yx*p.x + yy*p.y + yz*p.z)
            for p in (pose.pose.position for pose in poses)]


def _non_loopback_ipv4s():
    try:
        res = subprocess.run(["ip", "-4", "-o", "addr", "show", "up"],
                             capture_output=True, text=True, timeout=2)
        ips = set()
        for line in (res.stdout or "").splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[1] != "lo":
                ips.add(parts[3].split("/")[0])
        return frozenset(ips)
    except Exception:
        return frozenset()


def run(args, hub):
    import numpy as np
    import rclpy
    import tf2_ros
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry, OccupancyGrid, Path
    from nav_msgs.srv import GetMap
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.duration import Duration
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage, PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Bool, Empty, String
    from std_srvs.srv import SetBool, Trigger

    try:
        from nav_interfaces.msg import MissionStatus, Waypoint
        from nav_interfaces.srv import StartMission
    except ImportError:
        MissionStatus = Waypoint = StartMission = None

    class WebConsoleNode(Node):
        def __init__(self, context):
            super().__init__("web_console", context=context)
            self._cb = ReentrantCallbackGroup()
            self._img_sub = None
            self._img_lock = threading.Lock()
            self._map_req_inflight = False
            self._pending_paths = {}
            self._cloud_lock = threading.Lock()
            self._latest_cloud = None
            self._mapping_cb = MutuallyExclusiveCallbackGroup()
            self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)

            self.create_subscription(OccupancyGrid, args.map_topic, self._on_map, latched)
            live_path_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            for layer, topic in PATH_TOPICS.items():
                self.create_subscription(Path, topic, partial(self._queue_path, layer),
                                         latched if layer == "global" else live_path_qos)
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, qos_profile_sensor_data)
            self.create_subscription(Twist, args.cmd_vel_topic, self._on_cmd, qos_profile_sensor_data)
            self.create_subscription(String, "/waypoint_manager/system_health", self._on_health,
                                     qos_profile_sensor_data)
            self.create_subscription(PointCloud2, args.cloud_topic, self._on_cloud,
                                     qos_profile_sensor_data, callback_group=self._mapping_cb)
            if MissionStatus is not None:
                self.create_subscription(MissionStatus, "/waypoint_manager/status", self._on_status,
                                         qos_profile_sensor_data)

            self._chassis_client = None
            if hub.runtime.chassis_enable_service:
                self._chassis_client = self.create_client(
                    SetBool, hub.runtime.chassis_enable_service, callback_group=self._cb)
                self.create_subscription(Bool, hub.runtime.chassis_state_topic,
                                         lambda msg: hub.nav.update_chassis_enabled(bool(msg.data)), latched)
            self._cmd_pub = self.create_publisher(Twist, args.cmd_vel_topic, 1)
            self._neupan_stop_pub = self.create_publisher(Empty, "/neupan/stop", 10)
            self._estop_pub = self.create_publisher(Bool, "/emergency_stop", 10)
            self._live_map_pub = self.create_publisher(OccupancyGrid, args.live_map_topic, latched)

            self._triggers = {n: self.create_client(Trigger, n, callback_group=self._cb) for n in TRIGGER_SERVICES}
            self._map_client = self.create_client(GetMap, MAP_SERVER_GET_MAP, callback_group=self._cb)
            self._start_client = (self.create_client(StartMission, START_MISSION_SERVICE, callback_group=self._cb)
                                  if StartMission is not None else None)
            self.create_timer(1.0 / args.pose_hz, self._on_pose_tick)
            self.create_timer(2.0, self._poll_map_service, callback_group=self._cb)
            self.create_timer(0.04, lambda: hub.nav.tick())
            self.create_timer(1.0 / args.mapping_hz, self._mapping_tick,
                              callback_group=self._mapping_cb)
            if self._chassis_client is not None:
                self.create_timer(1.0, self._poll_chassis_presence)
            hub.live_grid.set_available(True)

        def _on_map(self, msg):
            info = msg.info
            if info.width > 0 and info.height > 0 and len(msg.data) >= info.width * info.height:
                hub.console.set_map(info.width, info.height, info.resolution,
                                    info.origin.position.x, info.origin.position.y, array("b", msg.data))

        def _poll_map_service(self):
            if hub.console.snapshot()["map"] is not None or self._map_req_inflight:
                return
            if not self._map_client.service_is_ready():
                return
            self._map_req_inflight = True
            fut = self._map_client.call_async(GetMap.Request())

            def _done(f):
                self._map_req_inflight = False
                try:
                    res = f.result()
                    if res is not None:
                        self._on_map(res.map)
                except Exception:
                    pass

            fut.add_done_callback(_done)

        def _on_pose_tick(self):
            self._flush_paths()
            try:
                tf = self.tf_buffer.lookup_transform(args.map_frame, args.base_frame, Time())
            except tf2_ros.TransformException:
                hub.console.clear_pose()
                return
            t, r = tf.transform.translation, tf.transform.rotation
            hub.console.set_pose(t.x, t.y, yaw_from_quaternion(r.x, r.y, r.z, r.w))

        def _queue_path(self, layer, msg):
            # Both this subscription and the pose timer use the default mutually exclusive group.
            self._pending_paths[layer] = (msg, time.monotonic())

        def _flush_paths(self):
            # Sample only the latest path per layer at the pose rate, not every MPC tick.
            for layer, (msg, received_at) in tuple(self._pending_paths.items()):
                frame = msg.header.frame_id
                if (not frame or len(msg.poses) < 2
                        or any(p.header.frame_id not in ("", frame) for p in msg.poses)
                        or (layer != "global" and time.monotonic() - received_at > LIVE_PATH_MAX_AGE_SEC)):
                    hub.console.set_path(layer, ())
                else:
                    transform = None
                    if frame != args.map_frame:
                        try:
                            transform = self.tf_buffer.lookup_transform(
                                args.map_frame, frame, Time.from_msg(msg.header.stamp)).transform
                        except tf2_ros.TransformException:
                            # The global path is latched and might arrive before the TF tree.
                            hub.console.set_path(layer, ())
                            continue
                    hub.console.set_path(layer, _path_xy(msg.poses, transform), received_at=received_at)
                del self._pending_paths[layer]

        def _on_odom(self, msg):
            p, q, v, w = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear, msg.twist.twist.angular
            hub.on_odom(p.x, p.y, v.x, v.y, w.z, yaw_from_quaternion(q.x, q.y, q.z, q.w))

        def _on_cloud(self, msg):
            with self._cloud_lock:
                self._latest_cloud = msg

        def _lookup_transform(self, target, source, stamp):
            try:
                return self.tf_buffer.lookup_transform(
                    target, source, stamp, timeout=Duration(seconds=0.05))
            except tf2_ros.TransformException:
                # Odin cloud stamps can be slightly ahead of the odometry TF.
                # A latest-common-time lookup is preferable for the persistent
                # grid because dropping every future-stamped cloud stalls it.
                if getattr(stamp, "nanoseconds", 0) == 0:
                    raise
                return self.tf_buffer.lookup_transform(
                    target, source, Time(), timeout=Duration(seconds=0.05))

        @staticmethod
        def _cloud_xyz(msg):
            points = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True)
            if len(points) == 0:
                return np.empty((0, 3), dtype=np.float32)
            return np.asarray(points, dtype=np.float32).reshape((-1, 3))

        def _process_cloud(self, msg):
            has_stamp = bool(msg.header.stamp.sec or msg.header.stamp.nanosec)
            stamp = Time.from_msg(msg.header.stamp) if has_stamp else Time()
            source_frame = str(msg.header.frame_id or "")
            if not source_frame:
                raise ValueError("点云 header.frame_id 为空")

            points_source = self._cloud_xyz(msg)
            if source_frame == args.height_frame:
                points_height = points_source
            else:
                source_to_height = self._lookup_transform(args.height_frame, source_frame, stamp)
                points_height = transform_points(
                    points_source, transform_to_matrix(source_to_height.transform))
            points_height = filter_points(
                points_height, args.min_height, args.max_height,
                min_range=args.range_min, max_range=args.range_max)
            if len(points_height) == 0:
                hub.live_grid.set_error("")
                return

            if args.height_frame == args.mapping_map_frame:
                points_map = points_height
                origin = (0.0, 0.0, 0.0)
            else:
                height_to_map = self._lookup_transform(
                    args.mapping_map_frame, args.height_frame, stamp)
                points_map = transform_points(
                    points_height, transform_to_matrix(height_to_map.transform))
                translation = height_to_map.transform.translation
                origin = (translation.x, translation.y, translation.z)

            hub.live_grid.set_error("")
            hub.live_grid.update(points_map, origin)

        def _mapping_tick(self):
            with self._cloud_lock:
                cloud = self._latest_cloud
                self._latest_cloud = None
            mapping_enabled = hub.live_grid.status()["enabled"]
            if mapping_enabled and cloud is not None:
                try:
                    self._process_cloud(cloud)
                except (ValueError, tf2_ros.TransformException) as exc:
                    hub.live_grid.set_error("点云建图失败：{}".format(exc))
                except Exception as exc:
                    hub.live_grid.set_error("点云建图异常：{}".format(exc))
            preview = hub.publish_live_map()
            if preview is not None:
                self._publish_live_map_topic(preview)

        def _publish_live_map_topic(self, preview):
            width, height, resolution, origin_x, origin_y, data = preview
            msg = OccupancyGrid()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = args.mapping_map_frame
            msg.info.width = int(width)
            msg.info.height = int(height)
            msg.info.resolution = float(resolution)
            msg.info.origin.position.x = float(origin_x)
            msg.info.origin.position.y = float(origin_y)
            msg.info.origin.orientation.w = 1.0
            msg.data = data
            self._live_map_pub.publish(msg)

        def _on_cmd(self, msg):
            hub.on_cmd_vel(msg.linear.x, msg.linear.y, msg.angular.z)

        def _on_health(self, msg):
            hub.update_system_health_json(msg.data)

        def _on_status(self, msg):
            tgt = msg.current_target
            hub.on_mission_status({
                "state": msg.state,
                "mission_id": msg.mission_id,
                "current_waypoint_idx": int(msg.current_waypoint_idx),
                "total_waypoints": int(msg.total_waypoints),
                "distance_to_target_m": float(msg.distance_to_target_m),
                "progress_percent": float(msg.progress_percent),
                "dwell_remaining_sec": float(msg.dwell_remaining_sec),
                "target": {"x": tgt.position.x, "y": tgt.position.y,
                           "yaw": yaw_from_quaternion(tgt.orientation.x, tgt.orientation.y,
                                                      tgt.orientation.z, tgt.orientation.w)},
            })

        def _on_image(self, msg):
            hub.camera.on_compressed_frame(bytes(msg.data))

        def publish_cmd_vel(self, vx, vy, vyaw):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = float(vx), float(vy), float(vyaw)
            self._cmd_pub.publish(msg)

        def publish_neupan_stop(self):
            self._neupan_stop_pub.publish(Empty())

        def publish_estop(self, active):
            self._estop_pub.publish(Bool(data=bool(active)))

        def subscribe_image(self):
            with self._img_lock:
                if self._img_sub is None:
                    self._img_sub = self.create_subscription(CompressedImage, args.image_topic, self._on_image,
                                                             qos_profile_sensor_data)

        def unsubscribe_image(self):
            with self._img_lock:
                if self._img_sub is not None:
                    self.destroy_subscription(self._img_sub)
                    self._img_sub = None

        def _call(self, name, client, request, timeout=5.0):
            if not client.wait_for_service(timeout_sec=2.0):
                return None, "服务 {} 当前未就绪（导航栈可能未启动）".format(name)
            future = client.call_async(request)
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if future.done():
                    return future.result(), None
                time.sleep(0.02)
            return None, "调用服务 {} 超时".format(name)

        def list_topics(self):
            return {name: list(types) for name, types in self.get_topic_names_and_types()}

        def _poll_chassis_presence(self):
            if (self.count_publishers(hub.runtime.chassis_state_topic) == 0
                    or not self._chassis_client.service_is_ready()):
                hub.nav.update_chassis_enabled(None)

        def set_chassis_enabled(self, enabled):
            if self._chassis_client is None:
                return False, '未配置 D1 桥使能服务'
            req = SetBool.Request()
            req.data = bool(enabled)
            res, err = self._call(hub.runtime.chassis_enable_service, self._chassis_client, req, timeout=2.0)
            if err:
                return False, err
            return bool(res.success), str(res.message)

        def call_trigger(self, name):
            client = self._triggers.get(name)
            if client is None:
                return False, "未知服务 {}".format(name)
            res, err = self._call(name, client, Trigger.Request(), timeout=2.0)
            if err:
                return False, err
            return bool(res.success), str(res.message)

        def start_mission(self, points, loop, temporary):
            if self._start_client is None:
                return False, "nav_interfaces 未安装，无法下发任务", ""
            req = StartMission.Request()
            req.waypoints = []
            for p in points:
                wp = Waypoint()
                wp.x, wp.y, wp.yaw = p["x"], p["y"], p["yaw"]
                wp.dwell_sec, wp.name = p["dwell_sec"], p["name"]
                req.waypoints.append(wp)
            req.loop, req.temporary = bool(loop), bool(temporary)
            res, err = self._call(START_MISSION_SERVICE, self._start_client, req, timeout=15.0)
            if err:
                return False, err, ""
            return bool(res.success), str(res.message), str(res.mission_id)

    stop_all = False

    def _on_sigterm(_signum, _frame):
        nonlocal stop_all
        stop_all = True

    try:
        signal.signal(signal.SIGTERM, _on_sigterm)
    except ValueError:
        pass
    while not stop_all:
        ctx = Context()
        rclpy.init(context=ctx)
        boot_ips = _non_loopback_ipv4s()
        hub.nav.update_chassis_enabled(None)
        node = WebConsoleNode(ctx)
        hub.bind(call_trigger=node.call_trigger, publish_cmd_vel=node.publish_cmd_vel,
                 publish_neupan_stop=node.publish_neupan_stop, publish_estop=node.publish_estop,
                 subscribe_image=node.subscribe_image, unsubscribe_image=node.unsubscribe_image,
                 start_mission=node.start_mission, list_topics=node.list_topics,
                 set_chassis_enabled=node.set_chassis_enabled)
        if hub.camera.enabled:
            node.subscribe_image()
        executor = MultiThreadedExecutor(num_threads=4, context=ctx)
        executor.add_node(node)
        rebind = threading.Event()

        def _watch_dds():
            no_pose_since = None
            while ctx.ok() and not rebind.is_set():
                time.sleep(3.0)
                cur_ips = _non_loopback_ipv4s()
                if not boot_ips and cur_ips:
                    rebind.set()
                    break
                st_active = hub.stack.status().get("session_active", False)
                has_pose = hub.console.snapshot()["pose"] is not None
                if st_active and not has_pose:
                    if no_pose_since is None:
                        no_pose_since = time.monotonic()
                    elif time.monotonic() - no_pose_since > 12.0:
                        rebind.set()
                        break
                else:
                    no_pose_since = None

        threading.Thread(target=_watch_dds, daemon=True).start()
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        try:
            while ctx.ok() and not rebind.is_set() and not stop_all:
                time.sleep(0.2)
            if not rebind.is_set():
                stop_all = True
        except KeyboardInterrupt:
            stop_all = True
        finally:
            rebind.set()
            hub.live_grid.set_available(False)
            hub.nav.update_chassis_enabled(None)
            try:
                executor.shutdown(timeout_sec=1.0)
            except Exception:
                pass
            try:
                node.destroy_node()
            except Exception:
                pass
            if ctx.ok():
                try:
                    rclpy.shutdown(context=ctx)
                except Exception:
                    pass
            spin_thread.join(timeout=2.0)
