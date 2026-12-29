"""Single server-owned capture session; the existing ROS worker owns the device lock."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import uuid

from web_console.odin_pair import capture_name


class PairCapture:
    def __init__(self, runtime):
        self.runtime = runtime
        self.lock = threading.RLock()
        self.preview = None
        self.proc = None
        self.view = dict(phase='idle', name='', session='', message='尚未开始采集')

    def status(self):
        with self.lock:
            return dict(self.view, available=self.runtime.robot == 'd1', active=self.proc is not None)

    def start(self, name=None):
        if self.runtime.robot != 'd1':
            raise ValueError('双地图采集仅适用于 D1')
        name = capture_name(name) if name else ''
        with self.lock:
            if self.proc is not None:
                raise ValueError('已有采集任务，请等待当前操作完成')
            script = Path(self.runtime.repo_root) / 'scripts/odin_pair.py'
            proc = subprocess.Popen([sys.executable, '-u', str(script), 'capture', name or 'unnamed', '--web-control'],
                                    cwd=self.runtime.repo_root, env=dict(os.environ, ROS_DOMAIN_ID=self.runtime.domain),
                                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, encoding='utf-8', errors='replace', start_new_session=True)
            self.preview = None
            self.proc = proc
            self.view = dict(phase='starting', session=uuid.uuid4().hex, name=name, message='正在检查设备并启动建图')
            threading.Thread(target=self._watch, args=(proc,), daemon=True).start()
            return dict(ok=True, capture=self.status())

    def command(self, action, session, name=None):
        with self.lock:
            phase = self.view['phase']
            allowed = {'save': ('capturing',), 'cancel': ('starting', 'waiting', 'capturing')}
            if (not self.proc or session != self.view['session'] or phase not in allowed.get(action, ())):
                raise ValueError('会话已改变或当前阶段不接受此操作，请刷新状态')
            if action == 'save':
                name = capture_name(self.view['name'] if name is None else name)
                root = Path(self.runtime.maps_dir)
                if (root / 'pairs' / name).exists() or (root / (name + '.yaml')).exists():
                    raise ValueError('已有同名地图，请更换名称；采集仍在继续')
                self.view['name'] = name
            self.proc.stdin.write(('save ' + name if action == 'save' else action) + '\n')
            self.proc.stdin.flush()
            self.view.update(phase='requested', message='已提交保存请求' if action == 'save' else '正在放弃采集')
            return dict(ok=True, capture=self.status())

    def frame(self, session, version):
        with self.lock:
            if not self.proc or self.view['session'] != session or not self.preview or str(self.preview['version']) == version:
                return None
            return self.preview

    def _watch(self, proc):
        last = ''
        terminal = None
        with proc.stdout:
            for line in proc.stdout:
                line = line.strip()
                if not line.startswith('PAIR:'):
                    last = line[-1000:] or last
                    continue
                try:
                    phase, message = json.loads(line[5:])
                except (TypeError, ValueError):
                    continue
                with self.lock:
                    if phase == 'preview':
                        self.preview = message
                    elif phase in ('published', 'cancelled'):
                        terminal = phase, message
                    elif phase == 'rename':
                        self.view.update(phase='capturing', message=message)
                    elif phase in ('waiting', 'capturing', 'saving', 'publishing'):
                        if self.view['phase'] != 'requested' or phase in ('saving', 'publishing'):
                            self.view.update(phase=phase, message=message)
        rc = proc.wait()
        with self.lock:
            proc.stdin.close()
            phase, msg = terminal if terminal and rc == 0 else ('failed', last or f'采集进程异常退出 ({rc})')
            self.view.update(phase=phase, message=msg)
            self.preview = None
            self.proc = None
