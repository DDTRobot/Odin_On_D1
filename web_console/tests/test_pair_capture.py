"""Exercise the actual Web/worker pipe and lifecycle without ROS or a robot."""
import time

import pytest

from web_console.pair_capture import PairCapture
from web_console.runtime import RobotRuntime


@pytest.fixture
def manager(tmp_path):
    script = tmp_path / 'scripts/odin_pair.py'
    script.parent.mkdir()
    script.write_text('''import json, sys, time
assert sys.argv[1] == 'capture' and sys.argv[3] == '--web-control'
def event(phase):
    print('PAIR:' + json.dumps([phase, phase]), flush=True)
event('waiting')
event('capturing')
command = input()
if command == 'cancel':
    event('cancelled')
else:
    assert command.startswith('save ')
    event('saving')
    if sys.argv[2] == 'broken':
        sys.exit('BIN transfer rc=-7')
    event('publishing')
    event('published')
''')
    return PairCapture(RobotRuntime(str(tmp_path), robot='d1'))


def wait(manager, phase):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        state = manager.status()
        if state['phase'] == phase:
            return state
        time.sleep(.01)
    pytest.fail(str(manager.status()))


@pytest.mark.parametrize('name,command,end', [('hall', 'save', 'published'), ('hall', 'cancel', 'cancelled'),
                                               ('broken', 'save', 'failed')])
def test_worker_lifecycle(manager, name, command, end):
    session = manager.start(name)['capture']['session']
    assert wait(manager, 'capturing')['active']
    with pytest.raises(ValueError):
        manager.start('second')
    with pytest.raises(ValueError):
        manager.command(command, 'stale')
    manager.command(command, session)
    with pytest.raises(ValueError):
        manager.command(command, session)
    result = wait(manager, end)
    assert not result['active']
    if end == 'failed':
        assert 'rc=-7' in result['message']


def test_invalid_start(manager):
    with pytest.raises(ValueError):
        manager.start('../escape')
    with pytest.raises(ValueError):
        PairCapture(RobotRuntime('/tmp')).start('hall')


def test_name_at_commit_and_retry(manager):
    from pathlib import Path
    session = manager.start()['capture']['session']
    wait(manager, 'capturing')
    root = Path(manager.runtime.maps_dir)
    (root / 'pairs' / 'exists').mkdir(parents=True)
    for invalid in ('中文', 'with-dash', 'space name', '../x', '', 'exists'):
        with pytest.raises(ValueError):
            manager.command('save', session, invalid)
        assert manager.status()['phase'] == 'capturing'
    manager.command('save', session, '_site01')
    assert wait(manager, 'published')['name'] == '_site01'
