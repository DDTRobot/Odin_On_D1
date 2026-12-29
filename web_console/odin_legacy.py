"""Evidence for the stock, same-host D1 driver (which has no GetMapState).

Do not scan for the newest BIN. Only the active driver's post-request trigger
and completion records for the same path can commit a transfer.
"""
import os
import re
import time
from pathlib import Path
from types import SimpleNamespace

import yaml


class LegacyDriver:
    def __init__(self, repo):
        processes = []
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                if (proc/'comm').read_text().strip() == 'host_sdk_sample':
                    processes.append(proc)
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                pass
        if len(processes) != 1:
            raise RuntimeError('兼容模式需要同机唯一的 host_sdk_sample 驱动')
        self.proc, = processes
        fds = [p for p in (self.proc/'fd').iterdir() if p.is_file()]
        self.log_fd = self.find_fd(fds, rf'host_sdk_sample_{self.proc.name}_\d+\.log')
        self.conn_fd = self.find_fd(fds, r'dev_status\.csv')
        conn = self.conn_fd.resolve(strict=True)
        match = re.fullmatch(r'Driver_(\d{8}_\d{6})', conn.parent.parent.name)
        if not match:
            raise RuntimeError('无法识别当前 Odin 驱动会话目录')
        self.connection = f'legacy:{self.proc.name}:{conn.parent}'
        self.identity = self.identify()
        self.log = self.log_fd.open('rb')
        self.log.seek(0, os.SEEK_END)
        argv = os.fsdecode((self.proc/'cmdline').read_bytes()).split('\0')
        params = Path(argv[argv.index('--params-file') + 1])
        config = Path(yaml.safe_load(params.read_text())['/**']['ros__parameters']['config_file'])
        if config.stat().st_mtime > params.stat().st_mtime:
            raise RuntimeError('驱动启动后配置发生变化，无法确认实际保存设置')
        keys = yaml.safe_load(config.read_text())['register_keys']
        self.auto = keys.get('mapping_result_file_name') == ''
        dest = keys['mapping_result_dest_dir'] or repo/'ddt_ws/src/odin_ros_driver/map'/match[1]
        self.dest = Path(dest)
        if not self.dest.is_absolute():
            raise RuntimeError('兼容模式不支持相对路径的 BIN 目录')

    @staticmethod
    def find_fd(fds, pattern):
        paths = [p for p in fds if re.fullmatch(pattern, p.resolve().name)]
        if len(paths) != 1:
            raise RuntimeError('无法确认当前 Odin 驱动日志或连接，请检查驱动日志设置')
        return paths[0]

    def identify(self):
        return [(p.resolve(strict=True), p.stat().st_ino) for p in (self.log_fd, self.conn_fd)]

    def guard(self):
        if self.identify() != self.identity:
            raise RuntimeError('Odin 驱动重启或设备重连，放弃本次操作')

    def mark(self):
        self.guard()
        self.log.seek(0, os.SEEK_END)
        return time.time_ns()

    def events(self, since, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.guard()
            offset = self.log.tell()
            line = self.log.readline()
            if not line.endswith(b'\n'):
                self.log.seek(offset)
                time.sleep(.1)
                continue
            m = re.fullmatch(rb'\[\w+\] \[(\d+)\.(\d{9})\] \[(service|map_transfer|odom)\]: (.*)\n', line)
            if m and int(m[1])*10**9 + int(m[2]) >= since:
                yield m[3].decode(), os.fsdecode(m[4])
        raise TimeoutError('未收到本次驱动完成日志（可能尚未刷盘）；不自动重试、不发布地图或启动导航')

    def save(self, dev, timeout=420):
        if not self.auto:
            raise ValueError('请将驱动 mapping_result_file_name 留空，避免覆盖 BIN')
        self.dest.mkdir(parents=True, exist_ok=True)  # stock mode=0 may not create this folder
        existing = set(self.dest.glob('*.bin'))
        since = self.mark()
        dev.call('save_map', value=1)
        path = None
        for logger, msg in self.events(since, timeout):
            trigger = re.fullmatch(r'Map save triggered, will transfer to \[(.*)\]', msg)
            if logger == 'service' and trigger:
                candidate = Path(trigger[1])
                if (path or candidate.parent != self.dest or candidate in existing or
                        not re.fullmatch(r'map_\d{8}_\d{6}\.bin', candidate.name)):
                    raise RuntimeError('本次 BIN 路径不唯一、已存在或与驱动配置不符')
                path = candidate
            if logger == 'map_transfer':
                if not path or msg != f'Map transfer completed: {path}':
                    raise RuntimeError(f'本次保存未获得匹配的完成记录：{msg}')
                if path.is_symlink() or not path.is_file() or not path.stat().st_size:
                    raise RuntimeError('驱动报告完成，但本次 BIN 缺失或为空')
                return SimpleNamespace(path=str(path), connection=self.connection, job=None, mode_revision=None)
            if logger == 'service' and msg.startswith(('set_slam_mode:', 'set_reloc_map:')):
                raise RuntimeError('保存期间出现其他模式或上传操作')

    def restore(self, dev, path):
        # Current mode is unknown (browser/worker restart != driver startup).
        dev.call('set_slam_mode', mode=0)
        dev.wait_stream()
        since = self.mark()
        dev.call('set_reloc_map', map_path=str(path))
        started = False
        for logger, msg in self.events(since, 420):
            if logger == 'service' and msg == f'set_reloc_map: transferring [{path}]' and not started:
                started = True
            elif logger == 'map_transfer' and started and msg == f'Relocalization map swap completed: {path} (SLAM may restart asynchronously)':
                break
            elif logger in ('map_transfer', 'service'):
                raise RuntimeError(f'上传未获得匹配的完成记录：{msg}')
        since = self.mark()
        dev.call('set_slam_mode', mode=2)
        armed = False
        for logger, msg in self.events(since, 90):
            if logger == 'service' and msg.startswith('set_slam_mode: map_mode set to 2 ') and not armed:
                armed = True
            elif logger == 'odom' and armed and msg == 'relocalization success!':
                break
            elif logger in ('map_transfer', 'service'):
                raise RuntimeError(f'重定位期间设备状态发生变化：{msg}')
        dev.wait_stream()
        from rclpy.time import Time
        deadline = time.monotonic() + 10
        target = Time(nanoseconds=dev.odom_stamp)
        while time.monotonic() < deadline:
            self.guard()
            if dev.buf.can_transform('map', 'imu', target):
                return
            dev.spin()
        raise TimeoutError('未获得本次重定位的 map ← imu TF，不启动导航')
