"""One explicitly started local capture or offline projection per console."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading

from web_console.live_grid import GRID_NAME_RE, validate_map_name
from web_console.map_editor import MAX_CELLS


class PcdWorkflow:
    def __init__(self, runtime):
        self.runtime = runtime
        self.directory = Path.home() / 'maps'
        self.maps = Path(runtime.maps_dir)
        self.lock = threading.RLock()
        self.proc = None
        self.busy = False
        self.phase, self.message, self.result = 'idle', '尚未开始', ''

    def status(self):
        with self.lock:
            return dict(active=self.busy, phase=self.phase, message=self.message, result=self.result)

    def files(self):
        return sorted(p.stem for p in self.directory.glob('*.pcd') if GRID_NAME_RE.fullmatch(p.stem) and not p.is_symlink() and p.is_file())

    def command(self, action, name=None, output=None):
        if self.runtime.robot != 'd1':
            raise ValueError('此流程需要 D1 控制台')
        with self.lock:
            if action in ('save', 'cancel'):
                if self.phase != 'recording' or not self.proc:
                    raise ValueError('没有可操作的采集会话')
                self.proc.stdin.write(action + '\n'); self.proc.stdin.flush()
                self.phase, self.message = 'pending', '正在保存 PCD…' if action == 'save' else '正在放弃采集…'
                return {'ok': True}
            if self.busy or action not in ('capture', 'convert'):
                raise ValueError('操作无效或任务尚未结束')
            name = validate_map_name(name)
            self.directory.mkdir(parents=True, exist_ok=True)
            source = self.directory / (name + '.pcd')
            root = Path(self.runtime.repo_root)
            if action == 'capture':
                if os.path.lexists(source):
                    raise ValueError('同名 PCD 已存在，请更换名称')
                proc = subprocess.Popen([sys.executable, '-u', '-m', 'web_console.pcd_worker', str(self.directory), name],
                    cwd=root, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                    text=True, errors='replace', env=dict(os.environ, ROS_DOMAIN_ID=self.runtime.domain))
                self.proc = proc
                job = lambda: self._watch(proc)
            else:
                output = validate_map_name(output or name)
                if output == 'empty' or any(os.path.lexists(self.maps / (output + ext)) for ext in ('.pgm', '.yaml')):
                    raise ValueError('目标地图名已占用，请更换输出名称')
                if source.is_symlink() or not source.is_file():
                    raise ValueError('未找到本机 PCD 文件')
                job = lambda: self._convert(source, output)
            self.busy, self.result = True, ''
            self.phase, self.message = ('starting', '正在启动采集器') if action == 'capture' else ('converting', '正在离线转换…')
            threading.Thread(target=self._run, args=(job,), daemon=True).start()
            return {'ok': True}

    def _run(self, job):
        try:
            phase, message, result = job()
        except Exception as exc:
            phase, message, result = 'failed', str(exc), ''
        with self.lock:
            self.phase, self.message, self.result = phase, message, result
            self.busy, self.proc = False, None

    def _watch(self, proc):
        last, terminal = '', None
        with proc.stdout, proc.stdin:
            for line in proc.stdout:
                last = line.strip()[-600:] or last
                if not line.startswith('PCD:'):
                    continue
                phase, message = json.loads(line[4:])
                if phase in ('saved', 'idle'):
                    terminal = phase, message, ''
                else:
                    with self.lock:
                        if self.phase != 'pending' or message.startswith('保存失败'):
                            self.phase, self.message = phase, message
        if proc.wait() or not terminal:
            raise RuntimeError(last or '点云采集器异常退出')
        return terminal

    def _convert(self, source, output):
        self.maps.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=self.maps) as folder:
            prefix = Path(folder) / output
            script = Path(self.runtime.repo_root) / 'scripts/map_processing/pcd_to_pgm.py'
            cmd = [sys.executable, str(script), str(source), '-o', str(prefix), '-r', '0.10', '--max-cells', str(MAX_CELLS)]
            proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                  timeout=600, env=dict(os.environ, OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1'))
            if proc.returncode:
                raise ValueError(proc.stdout.strip()[-500:] or '转换失败')
            with prefix.with_suffix('.pgm').open('rb') as f:
                f.readline(); width, height = map(int, f.readline().split())
                if max(width, height) > 8192:
                    raise ValueError('二维地图超出编辑器尺寸上限（8192 格/边）')
            # Publish the YAML last; never replace an existing or edited map.
            pgm = self.maps / (output + '.pgm')
            os.link(prefix.with_suffix('.pgm'), pgm)
            try:
                os.link(prefix.with_suffix('.yaml'), self.maps / (output + '.yaml'))
            except OSError:
                pgm.unlink(); raise
        return 'converted', f'{output} 已生成（{width} × {height}，10 cm/格）', output
