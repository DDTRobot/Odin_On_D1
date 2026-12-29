import fcntl
from types import SimpleNamespace

import pytest
from web_console import odin_launch


@pytest.fixture
def launcher(tmp_path, monkeypatch):
    repo = tmp_path / 'repo'
    runtime = SimpleNamespace(repo_root=str(repo), maps_dir=str(repo/'maps'), robot='d1', domain='42')
    launcher = odin_launch.OdinLauncher(runtime, home=tmp_path)
    template = launcher.config
    template.parent.mkdir(parents=True)
    template.write_text('register_keys:\n  custom_map_mode: 2 # keep comment\n  mapping_result_dest_dir: ""\n  mapping_result_file_name: old.bin\n  streamctrl: 1\nother: [1, 2]\n')
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (None, None))
    return launcher, template


def test_launch_preserves_config(launcher, monkeypatch):
    driver, template = launcher
    calls = []
    monkeypatch.setattr(odin_launch.subprocess, 'Popen', lambda args, **kw: (
        calls.append((args, kw)) or SimpleNamespace(poll=lambda: None)))
    original = template.read_bytes()
    before = template.stat()
    assert driver.start()['state'] == 'starting'
    after = template.stat()
    assert template.read_bytes() == original
    assert (before.st_ino, before.st_mtime_ns) == (after.st_ino, after.st_mtime_ns)
    args, kw = calls[0]
    assert args[-1] == f'config_file:={driver.config}' and kw['env']['ROS_DOMAIN_ID'] == '42'
    with pytest.raises(ValueError, match='第二个实例'):
        driver.start()
    assert len(calls) == 1


def test_existing_external_driver_is_not_changed(launcher, monkeypatch):
    driver, _ = launcher
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (123, 'running'))
    with pytest.raises(ValueError, match='第二个实例'):
        driver.start()
    assert 'old.bin' in driver.config.read_text()


def test_device_lock_blocks_start(launcher):
    driver, _ = launcher
    pairs = driver.root/'maps/pairs'
    pairs.mkdir(parents=True)
    with (pairs/'.device.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        with pytest.raises(ValueError, match='地图操作'):
            driver.start()
    assert 'old.bin' in driver.config.read_text()


@pytest.mark.parametrize('state', ['running', 'starting'])
def test_detected_process_blocks_start(launcher, monkeypatch, state):
    driver, template = launcher
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (123, state))
    assert driver.status()['state'] == state
    with pytest.raises(ValueError, match='第二个实例'):
        driver.start()
    assert 'old.bin' in template.read_text()


def test_stop_managed_driver_once(launcher):
    driver, _ = launcher
    signals = []
    proc = SimpleNamespace(rc=None, send_signal=signals.append)
    proc.poll = lambda: proc.rc
    driver.proc = proc
    assert driver.stop()['state'] == 'stopping'
    assert driver.stop()['state'] == 'stopping'
    assert signals == [odin_launch.signal.SIGINT]
    with pytest.raises(ValueError, match='第二个实例'):
        driver.start()
    proc.rc = -2
    assert driver.status()['state'] == 'stopped'


def test_stop_never_signals_unverified_external_driver(launcher, monkeypatch):
    driver, _ = launcher
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (123, 'running'))
    assert not driver.status()['managed']
    with pytest.raises(ValueError, match='无法确认外部驱动归属'):
        driver.stop()


def test_stop_verified_external_launch(launcher, monkeypatch):
    driver, _ = launcher
    sent = []
    monkeypatch.setattr(odin_launch, 'ignores_sigint', lambda pid: False)
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (123, 'running'))
    monkeypatch.setattr(driver, 'external_launcher', lambda pid: 122 if pid == 123 else None)
    # Return a real descriptor so the production cleanup is exercised.
    monkeypatch.setattr(odin_launch.os, 'pidfd_open', lambda pid: odin_launch.os.open('/dev/null', 0))
    monkeypatch.setattr(odin_launch.signal, 'pidfd_send_signal', lambda fd, sig: sent.append(sig))
    assert driver.status()['can_stop'] and not driver.status()['managed']
    assert driver.stop()['state'] == 'stopping'
    assert driver.stop()['state'] == 'stopping'
    assert sent == [odin_launch.signal.SIGINT]
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (None, None))
    assert driver.status()['state'] == 'stopped'


def test_stop_timeout_does_not_allow_start(launcher, monkeypatch):
    driver, _ = launcher
    clock = [100.]
    monkeypatch.setattr(odin_launch.time, 'monotonic', lambda: clock[0])
    signals = []
    driver.proc = SimpleNamespace(poll=lambda: None, send_signal=signals.append)
    assert driver.stop()['state'] == 'stopping'
    clock[0] += odin_launch.STOP_TIMEOUT
    assert driver.status()['state'] == 'stop_timeout'
    assert driver.status()['can_stop']
    with pytest.raises(ValueError, match='第二个实例'):
        driver.start()
    assert driver.stop()['state'] == 'stopping'
    assert signals == [odin_launch.signal.SIGINT] * 2


def test_launch_resets_inherited_sigint(launcher, monkeypatch):
    import subprocess
    driver, _ = launcher
    setup = driver.root/'ddt_ws/setup.bash'
    setup.write_text('export PATH="$(dirname "${BASH_SOURCE[0]}"):$PATH"\n')
    ros2 = setup.with_name('ros2')
    ros2.write_text('#!/usr/bin/python3\n'
                    'import signal\n'
                    'assert signal.getsignal(signal.SIGINT) == signal.default_int_handler\n')
    ros2.chmod(0o755)
    popen = subprocess.Popen
    # Simulate nohup/background inheritance immediately before exec.
    monkeypatch.setattr(odin_launch.subprocess, 'Popen', lambda args, **kw: popen(
        ['/bin/bash', '-c', 'trap "" INT; exec "$@"', 'background', *args], **kw))
    driver.start()
    assert driver.proc.wait(timeout=5) == 0, driver.log.read_text()


@pytest.mark.parametrize('private_session', [True, False])
def test_stop_old_background_launch_only_in_private_session(launcher, monkeypatch, private_session):
    driver, _ = launcher
    monkeypatch.setattr(odin_launch, 'driver_process', lambda: (123, 'running'))
    monkeypatch.setattr(driver, 'external_launcher', lambda pid: 122)
    monkeypatch.setattr(odin_launch, 'ignores_sigint', lambda pid: True)
    monkeypatch.setattr(odin_launch.os, 'pidfd_open', lambda pid: odin_launch.os.open('/dev/null', 0))
    monkeypatch.setattr(odin_launch.os, 'getsid', lambda pid: 122 if private_session else 1)
    monkeypatch.setattr(odin_launch.os, 'getpgid', lambda pid: 122)
    sent = []
    monkeypatch.setattr(odin_launch.os, 'killpg', lambda group, sig: sent.append((group, sig)))
    if private_session:
        assert driver.stop()['state'] == 'stopping'
        assert sent == [(122, odin_launch.signal.SIGINT)]
    else:
        with pytest.raises(ValueError, match='不在独立会话'):
            driver.stop()
        assert sent == []
