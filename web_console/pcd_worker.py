"""Isolated D1 pointcloud_saver session. Parent owns stdin; EOF discards the session."""
import json
import os
from pathlib import Path
import runpy
import select
import sys
import tempfile
import time


def emit(phase, message):
    print('PCD:' + json.dumps([phase, message], ensure_ascii=False), flush=True)


def capture(directory, name):
    import rclpy
    from pointcloud_saver.srv import SaveMap
    from std_srvs.srv import Trigger
    source = Path(__file__).resolve().parents[1] / 'ddt_ws/src/pointcloud_saver/scripts/pointcloud_saver_node.py'
    saver = runpy.run_path(str(source))['PointCloudSaver']
    with tempfile.TemporaryDirectory(dir=directory) as tmp:
        params = dict(save_dir=tmp, target_frame='odom', online_voxel_size='0.10', max_points=500000,
                      auto_publish='false', save_rgb='false', pcd_binary='true')
        args = ['--ros-args', '-r', '__node:=web_pcd_capture']
        for key, value in params.items():
            args.extend(['-p', f'{key}:={value}'])
        rclpy.init(args=args)
        node = saver()
        try:
            node.start_recording_callback(Trigger.Request(), Trigger.Response())
            emit('recording', '等待有效点云和 TF')
            next_report = 0
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
                if time.monotonic() >= next_report:
                    count = len(node.voxel_map)
                    emit('recording', f'已接收 {node.frame_count} 帧，{count} 个体素' +
                         ('；已达上限，请保存并分段采集' if count >= node.max_points else ''))
                    next_report = time.monotonic() + 2
                if not select.select([sys.stdin], [], [], 0)[0]:
                    continue
                command = sys.stdin.readline().strip()
                if command != 'save':
                    emit('idle', '已放弃本次采集'); return
                node.stop_recording_callback(Trigger.Request(), Trigger.Response())
                req = SaveMap.Request(filename=name, voxel_size=.10, apply_statistical_filter=False)
                result = node.save_map_callback(req, SaveMap.Response())
                if result.success:
                    os.link(Path(tmp) / (name + '.pcd'), directory / (name + '.pcd'))
                    emit('saved', f'{name}.pcd 已保存：{result.filtered_points} 点'); return
                # Empty cloud / transient disk error: keep accumulated points for retry.
                node.start_recording_callback(Trigger.Request(), Trigger.Response())
                emit('recording', '保存失败，继续采集：' + result.message)
                next_report = time.monotonic() + 8
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    capture(Path(sys.argv[1]), sys.argv[2])
