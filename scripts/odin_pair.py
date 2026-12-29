#!/usr/bin/env python3
"""Same-host D1 paired-map capture / navigation preflight (ROS 2 Humble)."""
import argparse
import base64
import fcntl
import json
import os
from pathlib import Path
import select
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from web_console.live_grid import LiveGrid, filter_points, transform_points, transform_to_matrix, validate_map_name
from web_console.odin_legacy import LegacyDriver
from web_console.odin_pair import FusionWindow, verify, capture_name, check, mode, publish, restore, transfer

MAPS = ROOT / 'ddt_ws/src/map_planner/maps'
STORE = MAPS / 'pairs'


class Device:
    def __init__(self, node):
        import rclpy
        from odin_ros_driver import srv
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        self.ros, self.node = rclpy, node
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, node)
        self.clients = {n: (t, node.create_client(t, '/odin1/' + n)) for n, t in (
            ('save_map', srv.SaveMap), ('set_reloc_map', srv.SetRelocMap), ('set_slam_mode', srv.SetSlamMode))}
        for name, (_, client) in self.clients.items():
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError(f'/odin1/{name} 不可用，请检查驱动和 ROS 域')
        self.legacy = None
        typ = getattr(srv, 'GetMapState', None)
        if typ is not None:
            client = node.create_client(typ, '/odin1/get_map_state')
            if client.wait_for_service(timeout_sec=2):
                self.clients['get_map_state'] = (typ, client)
        if 'get_map_state' not in self.clients:
            self.legacy = LegacyDriver(ROOT)
        self.odom_stamp = None
        self.odom_received = 0.
        node.create_subscription(Odometry, '/odin1/odometry', self.odom, qos_profile_sensor_data)

    def odom(self, msg):
        self.odom_received = time.monotonic()
        self.odom_stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def spin(self):
        self.ros.spin_once(self.node, timeout_sec=.05)

    def idle(self):
        names = {name for name, ns in self.node.get_node_names_and_namespaces()}
        if names.intersection({'map_server', 'map_planner', 'waypoint_manager', 'mission_manager', 'user_command_node'}):
            raise RuntimeError('请先停止导航栈和底盘指令桥')

    def call(self, name, **kwargs):
        typ, client = self.clients[name]
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f'/odin1/{name} 不可用；请检查驱动版本和 ROS_DOMAIN_ID')
        fut = client.call_async(typ.Request(**kwargs))
        self.ros.spin_until_future_complete(self.node, fut, timeout_sec=8)
        if not fut.done():
            raise TimeoutError(f'{name} 响应超时，不自动重发')
        res = fut.result()
        if not getattr(res, 'success', True):
            raise RuntimeError(f'{name} 被拒绝 rc={res.rc}')
        return res

    def state(self):
        s = self.call('get_map_state')
        if not s.connected:
            raise RuntimeError('Odin 未连接')
        return s

    def wait_stream(self):
        before = self.odom_stamp
        deadline = time.monotonic() + 20
        count = 0
        while time.monotonic() < deadline:
            self.spin()
            stamp = self.odom_stamp
            if stamp and stamp != before:
                count = count + 1 if before and stamp > before else 1
                before = stamp
                if count >= 3:
                    return
        raise TimeoutError('没有收到连续的新 Odin 里程计')

    def wait_localized(self, armed, baseline_frames):
        from rclpy.time import Time
        self.wait_stream()
        target = None
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            s = check(self.state(), armed)
            if (s.reloc_frames > baseline_frames and self.odom_stamp
                    and time.monotonic() - self.odom_received < 1):
                # Check a recent stamp, not a perpetually advancing leading edge.
                if target is None or self.odom_stamp - target > 10**9:
                    target = self.odom_stamp
                if self.buf.can_transform('map', 'imu', Time(nanoseconds=target)):
                    return
            self.spin()
            time.sleep(.05)
        raise TimeoutError('未获得本次重定位成功帧及 map ← imu TF，不启动导航')


def capture(dev, name, managed=False):
    def report(phase, message):
        if managed:
            print('PAIR:' + json.dumps([phase, message], ensure_ascii=False), flush=True)
        else:
            print(message, flush=True)

    import numpy as np
    from rclpy.time import Time
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import read_points_numpy

    if not managed and ((STORE / name).exists() or (MAPS / (name + '.yaml')).exists()):
        raise ValueError('已有同名地图，请使用新名称')
    if not managed and not sys.stdin.isatty():
        raise ValueError('建图需要交互终端；停稳后输入 save 才会保存')
    dev.idle()
    if dev.legacy:
        if not dev.legacy.auto:
            raise ValueError('请将驱动 mapping_result_file_name 留空')
        # The stock driver has no mode readback. Explicitly start a distinct
        # mapping session, even on a second capture without a driver restart.
        dev.legacy.guard()
        dev.call('set_slam_mode', mode=0)
        dev.wait_stream()
        dev.call('set_slam_mode', mode=1)
        guard = dev.legacy.guard
    else:
        base = dev.state()
        if base.job and not base.finished:
            raise RuntimeError('上一地图传输尚未结束，请等待驱动完成')
        if not base.automatic_filename:
            raise ValueError('请将驱动 mapping_result_file_name 留空')
        if base.mode == 1:
            base = mode(dev, base, 0)
            dev.wait_stream()
        active = mode(dev, base, 1)
        guard = lambda: check(dev.state(), active)
    dev.wait_stream()
    guard()
    grid = LiveGrid(height_frame='imu', map_frame='odom')
    grid.set_enabled(True)
    fusion = FusionWindow()
    dev.node.create_subscription(PointCloud2, '/odin1/cloud_slam', fusion.receive,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    report('waiting', '等待有效点云和对应时刻的 TF。')
    ready = False
    started = time.monotonic()
    last_check = last_good = 0.
    last_preview = 0.
    last_log = started
    def tf_ready(msg):
        return dev.buf.can_transform('odom', 'imu', Time.from_msg(msg.header.stamp))

    while True:
        dev.spin()
        now = time.monotonic()
        if now - (last_good or started) > 30:
            raise TimeoutError('30 秒没有融合有效点云，请检查点云、TF、时间戳和高度切片')
        if now - last_check > 2:
            dev.idle()
            guard()
            last_check = now
        msg = fusion.take(time.monotonic(), tf_ready)
        if msg is not None:
            frame_start = time.monotonic()
            stamp = Time.from_msg(msg.header.stamp)
            tf = transform_to_matrix(dev.buf.lookup_transform('odom', 'imu', stamp).transform)
            xyz = read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            pts = filter_points(transform_points(xyz, np.linalg.inv(tf)), grid.min_height,
                                grid.max_height, grid.min_range, grid.max_range)
            update = grid.update(transform_points(pts, tf), tf[:3, 3])
            frame_end = time.monotonic()
            fusion.finish(frame_start, frame_end)
            if frame_end - last_log >= 10:
                dev.node.get_logger().info(f'二维融合 {(frame_end-frame_start)*1000:.0f} ms；累计跳帧 {fusion.skipped}')
                last_log = frame_end
            if update.get('error'):
                raise RuntimeError(update['error'])
            if update.get('points_used'):
                last_good = time.monotonic()
                if not ready and grid.status()['updates'] >= 3:
                    ready = True
                    report('capturing', '正在采集；走场结束后停稳' + ('并确认保存。' if managed else '，输入 save + 回车保存。'))
        if managed and last_good > last_preview and now - last_preview >= 1:
            packet = grid.map_packet()
            if packet:
                packet['png'] = base64.b64encode(packet['png']).decode('ascii')
                packet['version'] = packet.pop('generation')
                report('preview', packet)
            last_preview = time.monotonic()
        if select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if not line:
                raise RuntimeError('输入终端关闭，放弃保存')
            if managed and line.strip() == 'cancel':
                dev.idle()
                guard()
                if dev.legacy:
                    dev.call('set_slam_mode', mode=0)
                else:
                    mode(dev, active, 0)
                report('cancelled', '已终止建图并退出建图模式，未保存地图。')
                return
            if managed and line.startswith('save '):
                name = capture_name(line.rstrip('\n')[5:])
                if (STORE / name).exists() or (MAPS / (name + '.yaml')).exists():
                    report('rename', '地图已存在，请重新命名；仍在采集。')
                    continue
            if (managed and line.startswith('save ')) or (not managed and line.strip() == 'save'):
                if not last_good or time.monotonic() - last_good > 2 or grid.status()['updates'] < 3:
                    raise RuntimeError('栅格为空、过期或有效帧不足，不提交地图')
                break
    dev.idle()
    guard()
    grid.set_enabled(False)
    report('saving', '正在保存 BIN，等待驱动确认传输完成。')
    done = dev.legacy.save(dev) if dev.legacy else transfer(dev, active)
    report('publishing', 'BIN 保存成功，正在生成并校验地图包。')
    dest = publish(STORE, name, Path(done.path), grid, done)
    report('published', f'地图包已发布：{dest}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=['capture', 'preflight'])
    p.add_argument('name', type=validate_map_name)
    p.add_argument('--lock-fd', type=int, help=argparse.SUPPRESS)
    p.add_argument('--web-control', action='store_true', help=argparse.SUPPRESS)
    args = p.parse_args()
    import rclpy
    STORE.mkdir(exist_ok=True)
    lockpath = STORE / '.device.lock'
    with (lockpath.open('a') if args.lock_fd is None else os.fdopen(os.dup(args.lock_fd), 'a')) as lock:
        if not os.path.samestat(os.fstat(lock.fileno()), lockpath.stat()):
            raise ValueError('锁文件不匹配')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('设备正被导航启动或其他建图任务占用') from exc
        rclpy.init(args=[])
        node = rclpy.create_node('d1_pair_manager')
        try:
            dev = Device(node)
            if args.action == 'capture':
                capture(dev, args.name, managed=args.web_control)
            else:
                dev.idle()
                if dev.legacy:
                    dev.legacy.restore(dev, verify(STORE / args.name))
                else:
                    restore(dev, STORE / args.name)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, Exception) as exc:
        sys.exit(f'双地图操作已中止: {exc}')
