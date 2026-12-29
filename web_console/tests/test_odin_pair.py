from dataclasses import dataclass, replace
from pathlib import Path

import pytest

from web_console.live_grid import LiveGrid
from web_console.odin_pair import publish, verify, restore, transfer


@dataclass
class State:
    connection: str = 'boot:1'
    connected: bool = True
    mode: int = 1
    mode_revision: int = 1
    reloc_frames: int = 70
    job: int = 8
    automatic_filename: bool = True
    operation: str = 'save'
    path: str = ''
    finished: bool = True
    rc: int = 0


class Fake:
    def __init__(self, initial, fail=None):
        self.s = initial
        self.events = []
        self.pending = False
        self.fail = fail

    def state(self):
        result = self.s
        if self.pending:
            self.events.append('await-worker')
            self.s = replace(self.s, finished=True, **(self.fail or {}))
            self.pending = False
        return result

    def call(self, name, **req):
        self.events.append((name, req))
        if name == 'set_slam_mode':
            self.s = replace(self.s, mode=req['mode'], mode_revision=self.s.mode_revision + 1)
        else:
            self.pending = True
            self.s = replace(self.s, job=self.s.job + 1, finished=False,
                             operation='save' if name == 'save_map' else 'restore',
                             path=req.get('map_path', '/driver/output.bin'))

    def wait_stream(self):
        self.events.append('stream')

    def wait_localized(self, s, baseline_frames):
        assert baseline_frames == 70
        assert s.mode == 2 and s.finished
        self.events.append('localized')


@pytest.fixture
def bundle(tmp_path):
    grid = LiveGrid(map_frame='odom', height_frame='imu')
    grid.set_enabled(True)
    grid.update([[1, 0, 0]], [0, 0, 0])
    src = tmp_path / 'output.bin'
    src.write_bytes(b'session-specific-bin')
    return publish(tmp_path, 'lab', src, grid, State())


def test_exact_pair_restore(bundle):
    dev = Fake(State(mode=2))
    restore(dev, bundle)
    assert dev.events == [('set_slam_mode', {'mode': 0}), 'stream',
                          ('set_reloc_map', {'map_path': str(bundle / 'odin.bin')}),
                          'await-worker', ('set_slam_mode', {'mode': 2}), 'localized']


@pytest.mark.parametrize('file', ['odin.bin', 'grid.yaml', 'grid.pgm'])
def test_corrupt_map_never_touches_device(bundle, file):
    (bundle / file).write_bytes(b'wrong')
    dev = Fake(State())
    with pytest.raises(ValueError):
        restore(dev, bundle)
    assert not dev.events


@pytest.mark.parametrize('fault', [{'rc': -4}, {'connection': 'boot:2'}, {'job': 132}, {'mode_revision': 5}])
def test_failed_upload_never_arms_reloc(bundle, fault):
    dev = Fake(State(), fault)
    with pytest.raises(RuntimeError):
        restore(dev, bundle)
    assert not any(isinstance(e, tuple) and e[0] == 'set_slam_mode' for e in dev.events)


def test_save_uses_worker_path_not_latest():
    dev = Fake(State())
    done = transfer(dev, dev.s)
    assert done.finished and done.path == '/driver/output.bin'
    assert dev.events == [('save_map', {'value': 1}), 'await-worker']


def test_timeout_no_retry():
    dev = Fake(State())
    with pytest.raises(TimeoutError):
        transfer(dev, dev.s, timeout=0)
    assert len(dev.events) == 1


def test_no_partial_publish_or_replace(bundle):
    with pytest.raises(ValueError):
        publish(bundle.parent, 'lab', Path('/missing'), None, State())
    with pytest.raises(FileNotFoundError):
        publish(bundle.parent, 'new', Path('/missing'), None, State())
    assert not (bundle.parent / 'new').exists()
    assert verify(bundle).read_bytes() == b'session-specific-bin'


def test_web_selection_cannot_fall_back_to_flat_grid(bundle, monkeypatch):
    from web_console.runtime import RobotRuntime
    from web_console.stack import NavStack
    maps = bundle.parent / 'maps'
    (maps / 'pairs').mkdir(parents=True)
    bundle.rename(maps / 'pairs' / 'lab')
    stack = NavStack(str(bundle.parent), maps_dir=str(maps),
                     runtime=RobotRuntime.resolve(str(bundle.parent), 'd1'),
                     has_tmux=lambda: True, session_active=lambda: False)
    cmd = []
    monkeypatch.setattr(stack, '_spawn', lambda job, argv: cmd.extend(argv))
    assert stack.list_maps()[0]['name'] == 'pair:lab'
    stack.start('pair:lab', 'escape')
    assert '--pair=lab' in cmd
