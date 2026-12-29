"""D1 paired map transactions. No ROS imports: fake devices can exercise the protocol."""
import hashlib
import json
import os
import re
from pathlib import Path
import shutil
import tempfile
import time

from web_console.live_grid import validate_map_name

FILES = ('odin.bin', 'grid.yaml', 'grid.pgm')


def capture_name(name):
    if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9_]{1,64}', name):
        raise ValueError('地图名限 1–64 位英文字母、数字、下划线，不能含空格、中文或短横线')
    return name


def digest(path):
    if path.is_symlink() or not path.is_file() or not path.stat().st_size:
        raise ValueError(f'地图文件缺失或为空: {path}')
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def publish(root, name, source, grid, state):
    dest = root / validate_map_name(name)
    if dest.exists():
        raise ValueError(f'地图已存在: {dest}')
    with tempfile.TemporaryDirectory(dir=root, prefix='.stage-') as tmp:
        stage = Path(tmp) / 'bundle'
        stage.mkdir()
        shutil.copyfile(source, stage / FILES[0])
        grid.save(stage, 'grid')
        manifest = dict(version=1, name=name, connection=state.connection, job=state.job,
                        mode_revision=state.mode_revision, captured=time.time(), grid=grid.status(),
                        frame_contract='mapping-odom-is-bin-map',
                        sha256={f: digest(stage / f) for f in FILES})
        # Grid status includes the temporary output path; do not persist it.
        manifest['grid'].pop('last_saved', None)
        (stage / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        stage.rename(dest)  # same filesystem; readers never see a partial bundle
    return dest


def verify(folder):
    manifest = json.loads((folder / 'manifest.json').read_text())
    if (manifest.get('version') != 1 or manifest.get('name') != folder.name or
            manifest.get('frame_contract') != 'mapping-odom-is-bin-map' or
            manifest.get('sha256') != {f: digest(folder / f) for f in FILES}):
        raise ValueError(f'双地图清单或校验和不匹配: {folder}')
    import yaml
    if yaml.safe_load((folder / 'grid.yaml').read_text())['image'] != 'grid.pgm':
        raise ValueError('YAML 未引用包内的 grid.pgm')
    return folder / 'odin.bin'


def check(s, base, *, job=0, revision=0):
    if (not s.connected or s.connection != base.connection or s.job != base.job + job
            or s.mode_revision != base.mode_revision + revision):
        raise RuntimeError('设备重连、地图任务或模式被其他操作改变；已中止')
    return s


def mode(dev, base, value):
    dev.call('set_slam_mode', mode=value)
    s = check(dev.state(), base, revision=1)
    if s.mode != value:
        raise RuntimeError('模式不匹配')
    return s


def transfer(dev, base, path=None, timeout=420):
    if path is None:
        if base.mode != 1 or not base.automatic_filename:
            raise RuntimeError('保存要求 mode=1 且 mapping_result_file_name 为空，避免覆盖')
        dev.call('save_map', value=1)
    else:
        dev.call('set_reloc_map', map_path=os.fspath(path))
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        s = check(dev.state(), base, job=1)
        if s.operation != ('save' if path is None else 'restore') or (path and s.path != str(path)):
            raise RuntimeError('驱动返回的地图传输任务不匹配')
        if s.finished:
            if s.rc != 0:
                raise RuntimeError(f'Odin 地图传输失败 rc={s.rc}')
            return s
        time.sleep(.2)
    raise TimeoutError('地图传输超时，设备任务可能仍在执行；不自动重试')


def restore(dev, folder):
    path = verify(folder)
    base = dev.state()
    # Leave an existing reloc session before uploading; old reloc frames must
    # not be mistaken for evidence that this BIN localized successfully.
    if base.mode == 2:
        base = mode(dev, base, 0)
        dev.wait_stream()
    done = transfer(dev, base, path)
    armed = mode(dev, done, 2)
    dev.wait_localized(armed, done.reloc_frames)
    check(dev.state(), armed)


class FusionWindow:
    """Bound pending clouds and leave time for DDS/TF and the rest of the host."""
    def __init__(self):
        self.pending = []
        self.last_stamp = -1
        self.next_at = 0.
        self.skipped = 0

    def receive(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        if msg.header.frame_id != 'odom' or not ns:
            raise ValueError('期望 Odin /cloud_slam 使用带时间戳的 odom 帧')
        if ns <= self.last_stamp:
            raise ValueError('点云时间回退或重复，拒绝混合会话')
        self.last_stamp = ns
        self.pending.append(msg)
        if len(self.pending) > 5:
            self.pending.pop(0)
            self.skipped += 1

    def take(self, now, tf_ready):
        if now >= self.next_at:
            for i in reversed(range(len(self.pending))):
                msg = self.pending[i]
                if tf_ready(msg):
                    self.skipped += i
                    del self.pending[:i + 1]
                    return msg
        return None

    def finish(self, start, end):
        # At most 2 Hz; after an expensive frame leave at least its own
        # processing time free instead of immediately starting another one.
        self.next_at = max(start + .5, end + (end - start))
