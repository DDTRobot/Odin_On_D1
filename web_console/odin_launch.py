"""Manage the D1 Odin1 driver without modifying its configuration."""
import fcntl
import os
import signal
import subprocess
import time
from contextlib import contextmanager
from pathlib import Path

STOP_TIMEOUT = 20


def ignores_sigint(pid):
    status = Path(f'/proc/{pid}/status').read_text()
    mask = next(line.split()[1] for line in status.splitlines() if line.startswith('SigIgn:'))
    return bool(int(mask, 16) & (1 << (signal.SIGINT - 1)))


def driver_process():
    launch_pid = None
    for entry in Path('/proc').glob('[0-9]*'):
        try:
            args = (entry / 'cmdline').read_bytes().split(b'\0')
            if args and args[0].rsplit(b'/', 1)[-1] == b'host_sdk_sample':
                return int(entry.name), 'running'
            if b'launch' in args and b'odin_ros_driver' in args and b'odin1_ros2.launch.py' in args:
                launch_pid = int(entry.name)
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    return (launch_pid, 'starting') if launch_pid else (None, None)


class OdinLauncher:
    def __init__(self, runtime, home=None):
        self.runtime = runtime
        self.root = Path(runtime.repo_root)
        home = Path.home() if home is None else Path(home)
        self.config = self.root / 'ddt_ws/src/odin_ros_driver/config/control_command.yaml'
        self.log = home / '.config/odin/driver.log'
        self.proc = None
        self.stopping = False
        self.stop_deadline = None
        self.external_shutdown = None

    def external_launcher(self, driver_pid):
        """Accept only this workspace's SDK under a same-user Odin1 ROS launch."""
        if not driver_pid or not hasattr(os, 'pidfd_open') or not hasattr(signal, 'pidfd_send_signal'):
            return None
        try:
            child = Path(f'/proc/{driver_pid}')
            sdk = self.root / 'ddt_ws/install/odin_ros_driver/lib/odin_ros_driver/host_sdk_sample'
            if child.stat().st_uid != os.geteuid() or (child / 'exe').resolve(strict=True) != sdk.resolve(strict=True):
                return None
            ppid = int(next(line.split()[1] for line in (child / 'status').read_text().splitlines()
                            if line.startswith('PPid:')))
            parent = Path(f'/proc/{ppid}')
            if parent.stat().st_uid != os.geteuid():
                return None
            args = (parent / 'cmdline').read_bytes().split(b'\0')
            if args[1:5] != [b'/opt/ros/humble/bin/ros2', b'launch', b'odin_ros_driver', b'odin1_ros2.launch.py']:
                return None
            if (parent / 'exe').resolve(strict=True) != Path('/usr/bin/python3').resolve(strict=True):
                return None
            return ppid
        except (OSError, ValueError, StopIteration):
            return None

    def status(self):
        if self.runtime.robot != 'd1':
            return dict(ok=True, available=False)
        pid, detected = driver_process()
        rc = self.proc.poll() if self.proc else None
        managed = self.proc is not None and rc is None
        external = self.external_launcher(pid) if detected == 'running' else None
        external_stopping = bool(self.external_shutdown and pid in self.external_shutdown[:2])
        deadline = self.stop_deadline if managed else (self.external_shutdown[2] if external_stopping else None)
        stop_timed_out = bool(deadline is not None and time.monotonic() >= deadline)
        state = ('stopping' if self.stopping else 'starting') if managed and (self.stopping or not detected) else (
            detected or ('failed' if self.proc and rc and not self.stopping else 'stopped'))
        if external_stopping:
            state = 'stopping'
        if state == 'stopping' and stop_timed_out:
            state = 'stop_timeout'
        return dict(ok=True, available=True, state=state, pid=pid, exit_code=rc, managed=managed,
                    can_stop=state in ('running', 'stop_timeout') and (managed or external is not None),
                    config=str(self.config), log=str(self.log))

    @contextmanager
    def device_lock(self):
        if self.runtime.robot != 'd1':
            raise ValueError('仅 D1 支持此驱动入口')
        store = Path(self.runtime.maps_dir) / 'pairs'
        store.mkdir(parents=True, exist_ok=True)
        with (store / '.device.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('设备正在执行地图操作，暂不能启停驱动') from exc
            yield

    def start(self):
        with self.device_lock():
            if self.status()['state'] in ('running', 'starting', 'stopping', 'stop_timeout'):
                raise ValueError('已有 Odin 驱动运行或正在启动；不会启动第二个实例')
            self.log.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
            with self.log.open('ab') as log:
                self.proc = subprocess.Popen(
                    ['/usr/bin/env', '--default-signal=INT,TERM,QUIT',
                     'bash', '-c', 'source "$1" || exit 1; shift; exec ros2 launch odin_ros_driver odin1_ros2.launch.py "$@"',
                     'odin-web', str(self.root/'ddt_ws/setup.bash'), f'config_file:={self.config}'],
                    cwd=self.root/'ddt_ws', env=dict(os.environ, ROS_DOMAIN_ID=self.runtime.domain),
                    stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self.stopping = False
            self.stop_deadline = None
            self.external_shutdown = None
            return self.status()

    def stop(self):
        with self.device_lock():
            if not self.proc or self.proc.poll() is not None:
                pid, state = driver_process()
                if not pid:
                    return self.status()
                if self.external_shutdown and self.status()['state'] == 'stopping':
                    return self.status()
                launcher = self.external_launcher(pid) if state == 'running' else None
                if launcher is None:
                    raise ValueError('无法确认外部驱动归属，请用原启动方式停止')
                try:
                    fd = os.pidfd_open(launcher)
                    try:
                        if self.external_launcher(pid) != launcher:
                            raise ValueError('驱动进程已变化，请刷新状态后重试')
                        # Older Web launches inherited SIG_IGN from the background shell.
                        # Only signal a group if it is this launcher's private session.
                        if ignores_sigint(launcher):
                            if os.getsid(launcher) != launcher or os.getpgid(launcher) != launcher or os.getpgid(pid) != launcher:
                                raise ValueError('外部启动器忽略 SIGINT 且不在独立会话，请用原启动方式停止')
                            os.killpg(launcher, signal.SIGINT)
                        else:
                            signal.pidfd_send_signal(fd, signal.SIGINT)
                    finally:
                        os.close(fd)
                except ProcessLookupError as exc:
                    raise ValueError('驱动正在退出，请刷新状态') from exc
                self.external_shutdown = (pid, launcher, time.monotonic() + STOP_TIMEOUT)
                return self.status()
            if not self.stopping or self.status()['state'] == 'stop_timeout':
                # ROS launch forwards shutdown to its children and waits for them.
                self.proc.send_signal(signal.SIGINT)
                self.stopping = True
                self.stop_deadline = time.monotonic() + STOP_TIMEOUT
            return self.status()
