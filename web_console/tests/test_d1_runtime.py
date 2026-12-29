"""D1 web regressions; subprocesses are stub scripts, never real chassis/driver nodes."""
import json
import os
import shutil
import subprocess
import tempfile
import threading
import time
from pathlib import Path
from urllib.request import Request, urlopen

import pytest

from web_console.hub import MonitorStateHub
from web_console.recorder import BagRecorder, PRESETS, build_record_cmd
from web_console.run import _ensure_fastdds_large_shm, parse_args
from web_console.runtime import RobotRuntime
from web_console.server import make_server
from web_console.stack import NavStack
from web_console.teleop import NavigationAndTeleopController

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture
def runtime(monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '232')
    return RobotRuntime.resolve(str(ROOT), 'd1', 'd1_web_test')


def test_d1_runtime_uses_humble_direct_bridge_and_neupan(runtime):
    assert runtime.workspace == 'ddt_ws' and runtime.distro == 'humble'
    assert runtime.setup_file == str(ROOT / 'ddt_ws/setup.bash')
    assert runtime.session == 'ons2_d1'
    assert runtime.domain == '232'
    assert runtime.planners == ('neupan',)
    assert runtime.sensor_frame == 'odin1_base_link'
    assert runtime.mapping_height_frame == 'imu'
    assert runtime.mapping_map_frame == 'odom'
    assert runtime.snapshot()['mapping']['height_frame'] == 'imu'
    assert runtime.snapshot()['mapping']['map_frame'] == 'odom'
    assert runtime.chassis_enable_service == '/d1_web_test/user_command_node/enable'
    assert runtime.chassis_state_topic == '/d1_web_test/user_command_node/motion_enabled'


def test_namespace_override_and_profile_default(monkeypatch, tmp_path):
    monkeypatch.delenv('D1_CHASSIS_NAMESPACE', raising=False)
    monkeypatch.delenv('ROS_DOMAIN_ID', raising=False)
    profile = tmp_path / 'robots/d1/robot.yaml'
    profile.parent.mkdir(parents=True)
    profile.write_text('bridge:\n  native:\n    namespace: chassis_profile\n')
    assert RobotRuntime.resolve(str(tmp_path), 'd1').namespace == 'chassis_profile'
    monkeypatch.setenv('D1_CHASSIS_NAMESPACE', 'robot_override')
    assert RobotRuntime.resolve(str(tmp_path), 'd1').namespace == 'robot_override'
    assert RobotRuntime.resolve(str(tmp_path), 'd1', '/explicit/robot/').namespace == 'explicit/robot'
    assert RobotRuntime.resolve(str(tmp_path), 'd1').domain == '0'


@pytest.mark.parametrize('namespace', ['', 'bad-name', 'a//b', '1bad', 'a;echo bad'])
def test_invalid_namespace_rejected(namespace):
    with pytest.raises(ValueError, match='namespace'):
        RobotRuntime.resolve(str(ROOT), 'd1', namespace)


def test_d1_cli_and_fastdds_path(runtime, monkeypatch):
    args = parse_args(['--robot', 'd1', '--chassis-namespace', 'private_robot', '--no-tls'])
    assert args.robot == 'd1' and args.chassis_namespace == 'private_robot'
    monkeypatch.delenv('FASTRTPS_DEFAULT_PROFILES_FILE', raising=False)
    _ensure_fastdds_large_shm(runtime)
    assert '/ddt_ws/' in os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']


def test_d1_stack_defaults_and_mapless_selection(runtime):
    stack = NavStack(str(ROOT), runtime=runtime, session_active=lambda: False)
    assert stack.start_script.endswith('/scripts/ons2_d1.sh')
    assert stack.stop_script.endswith('/scripts/ons2_d1_stop.sh')
    assert stack.maps_dir == runtime.maps_dir
    assert 'empty' in [m['name'] for m in stack.list_maps()]
    assert stack.list_sru_policies() == []
    stack._has_tmux = lambda: True
    with pytest.raises(ValueError, match='规划器'):
        stack.start('empty', 'escape', planner='sru')


def test_d1_subprocess_receives_same_namespace_and_domain(runtime, tmp_path):
    script = tmp_path / 'fake_start.sh'
    script.write_text('echo "$ROS_DOMAIN_ID|$D1_CHASSIS_NAMESPACE|$*"\n')
    stack = NavStack(str(ROOT), runtime=runtime, start_script=str(script),
                     session_active=lambda: False, has_tmux=lambda: True)
    stack.start('empty', 'escape')
    deadline = time.monotonic() + 5
    while stack.status()['job']['running'] and time.monotonic() < deadline:
        time.sleep(.01)
    assert stack.status()['job']['returncode'] == 0
    assert stack.status()['log'] == ['232|d1_web_test|--map=empty --navigation-mode=escape']


def test_d1_record_command_and_presets(runtime, tmp_path):
    rec = BagRecorder(str(tmp_path), runtime=runtime)
    cmd = build_record_cmd(str(ROOT), '/tmp/bag path', ['/cmd_vel'], runtime.domain, runtime)
    assert '/opt/ros/humble/setup.bash' in cmd and '/ddt_ws/setup.bash' in cmd
    assert 'jazzy' not in cmd and 'ros2_ws' not in cmd
    assert 'ROS_DOMAIN_ID=232' in cmd and '--include-hidden-topics' in cmd
    assert rec.session == 'ons2_d1_bag'
    all_topics = [t for p in rec.presets.values() for t in p['topics']]
    assert not any('sw01' in t or '/nav_path/goal' in t for t in all_topics)
    assert '/d1_web_test/command/user_command' in all_topics
    assert '/d1_web_test/user_command_node/cmd_sent' in all_topics
    assert '/neupan/nav_path/_action/status' in all_topics
    assert '/sw01_cmd_vel_bridge/cmd_sent' in PRESETS['light']['topics']  # Original presets unchanged.


def gated_controller(gate=None):
    calls = []
    nav = NavigationAndTeleopController(require_chassis_gate=True,
        set_chassis_enabled_fn=gate,
        call_service_fn=lambda name: (calls.append(name) or (True, 'paused')))
    return nav, calls


def test_stop_disables_bridge_and_release_only_after_success():
    gates = []
    nav, _ = gated_controller(lambda enabled: (gates.append(enabled) or (True, 'ok')))
    nav.update_chassis_enabled(True)
    assert nav.execute_nav_command('emergency_stop')['ok']
    assert nav.estop_locked and gates == [False]
    assert not nav.execute_nav_command('resume')['ok']
    assert not nav.set_teleop_takeover(True)['ok']
    assert nav.execute_nav_command('release_emergency_stop')['ok']
    assert not nav.estop_locked and gates == [False, True]


def test_gate_failures_do_not_unlock_or_claim_stop_succeeded():
    nav, _ = gated_controller(lambda enabled: (False, 'service offline'))
    assert not nav.execute_nav_command('emergency_stop')['ok']
    assert nav.estop_locked
    assert not nav.execute_nav_command('release_emergency_stop')['ok']
    assert nav.estop_locked
    unbound, _ = gated_controller()
    assert not unbound.execute_nav_command('release_emergency_stop')['ok']
    assert not unbound.set_teleop_takeover(True)['ok']


def test_gate_state_is_not_hardware_feedback_or_optimistically_inferred():
    nav, _ = gated_controller(lambda enabled: (True, 'ok'))
    assert nav.execute_nav_command('release_emergency_stop')['ok']
    assert nav.get_status()['chassis_enabled'] is None
    assert not nav.execute_nav_command('resume')['ok']
    nav.update_chassis_enabled(True)
    assert nav.set_teleop_takeover(True)['ok']
    nav.update_chassis_enabled(None)
    with pytest.raises(RuntimeError):
        nav.set_teleop_velocity(.1, .1, .1)


def test_d1_http_metadata_and_gate_binding(runtime):
    hub = MonitorStateHub(runtime=runtime)
    gates = []
    hub.bind(call_trigger=lambda n: (True, 'ok'), publish_cmd_vel=lambda *a: None,
             publish_neupan_stop=lambda: None, publish_estop=lambda a: None,
             subscribe_image=lambda: None, unsubscribe_image=lambda: None,
             start_mission=lambda *a: (True, 'ok', 'fake'),
             set_chassis_enabled=lambda e: (gates.append(e) or (True, 'ok')))
    hub.stack._session_active = lambda: False
    server = make_server('127.0.0.1', 0, hub, enable_tls=False)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = 'http://127.0.0.1:' + str(server.server_address[1])
    def get(path):
        with urlopen(base + path, timeout=5) as response:
            return json.load(response)
    try:
        assert get('/api/state')['runtime']['robot'] == 'd1'
        assert get('/api/stack/state')['planners'] == ['neupan']
        record = get('/api/record/state')
        assert record['session'] == 'ons2_d1_bag'
        assert '/d1_web_test/user_command_node/motion_enabled' in record['presets']['nav']['topics']
        req = Request(base + '/api/nav/command', data=b'{"action":"emergency_stop"}',
                      headers={'Content-Type': 'application/json'}, method='POST')
        with urlopen(req, timeout=5) as response:
            assert json.load(response)['ok']
        assert gates == [False]
    finally:
        server.shutdown()
        server.server_close()


@pytest.fixture
def stub_repo(tmp_path):
    """All ROS and tmux commands are fakes; no actual process launched in a pane."""
    scripts = tmp_path / 'scripts'
    scripts.mkdir()
    for name in ('ons2_d1.sh', 'ons2_d1_stop.sh'):
        shutil.copy(ROOT / 'scripts' / name, scripts / name)
    module = tmp_path / 'web_console'
    module.mkdir()
    (module / '__init__.py').touch()
    shutil.copy(ROOT / 'web_console/runtime.py', module / 'runtime.py')
    maps = tmp_path / 'ddt_ws/src/map_planner/maps'
    maps.mkdir(parents=True)
    (maps / 'empty.yaml').write_text('image: empty.pgm\n')
    (maps / 'empty.pgm').write_bytes(b'P5')
    profile = tmp_path / 'robots/d1/robot.yaml'
    profile.parent.mkdir(parents=True)
    profile.write_text('name: d1\n')
    (tmp_path / 'ddt_ws/setup.bash').write_text('export PATH="'+str(tmp_path / 'bin')+':$PATH"\n')
    bin_dir = tmp_path / 'bin'
    bin_dir.mkdir()
    stub = '''#!/usr/bin/env python3
import json, os, pathlib, sys
root = pathlib.Path(os.environ['STUB_ROOT'])
with (root / 'calls.jsonl').open('a') as f: f.write(json.dumps([pathlib.Path(sys.argv[0]).name, *sys.argv[1:]])+'\\n')
a = sys.argv[1:]
state = root / 'session'
if pathlib.Path(sys.argv[0]).name == 'tmux':
    def arg(flag): return a[a.index(flag)+1]
    target = arg('-t') if '-t' in a else ''
    windows = json.loads(state.read_text()) if state.exists() else []
    if a[0] == 'has-session': sys.exit(0 if state.exists() else 1)
    if a[0] != 'new-session' and not state.exists():
        print('no server running on stub socket', file=sys.stderr)
        sys.exit(1)
    if a[0] in ('set-option', 'pipe-pane', 'send-keys') and not target.startswith('%'):
        # A bare =SESSION is not a window target for these commands.
        name = target.partition(':')[2].lstrip('=')
        if not name or name not in windows:
            print('no such window: '+target, file=sys.stderr)
            sys.exit(1)
    if a[0] == 'set-option' and os.environ.get('STUB_FAIL_WINDOW_OPTION'):
        print('injected window option failure', file=sys.stderr)
        sys.exit(1)
    if a[0] == 'new-session': state.write_text(json.dumps([arg('-n')]))
    if a[0] == 'new-window': state.write_text(json.dumps([*windows, arg('-n')]))
    if a[0] == 'kill-session': state.unlink(missing_ok=True)
    if a[0] == 'show-environment': print(a[-1]+'='+os.environ.get(a[-1], ''))
    if a[0] == 'list-windows': print('\\n'.join(windows))
    if a[0] == 'list-panes':
        if os.environ.get('STUB_DISAPPEAR_ON_LIST_PANES'):
            state.unlink(missing_ok=True)
            print('no server running on stub socket', file=sys.stderr)
            sys.exit(1)
        print('%1' if a[-1] == '#{pane_id}' else '1')
else:
    if a == ['topic', 'list']: print('/odin1/odometry\\n/odin1/cloud_slam\\n/map\\n/scan\\n/scan_360')
    if a == ['node', 'list'] and state.exists(): print('/'+os.environ['D1_CHASSIS_NAMESPACE']+'/user_command_node')
    if a == ['action', 'list'] and (state.exists() or os.environ.get('STUB_EXISTING_NAV')): print('/neupan/nav_path')
    if a == ['service', 'list']: print('/waypoint_manager/start_mission\\n/atomic_move/align')
'''
    for name in ('ros2', 'tmux'):
        path = bin_dir / name
        path.write_text(stub)
        path.chmod(0o755)
    env = {**os.environ, 'PATH': str(bin_dir) + ':' + os.environ.get('PATH', ''), 'STUB_ROOT': str(tmp_path), 'ROS_DOMAIN_ID': '232',
           'D1_CHASSIS_NAMESPACE': 'private_chassis', 'D1_LOG_DIR': str(tmp_path / 'logs'),
           'D1_ODIN_LAUNCH': '', 'D1_REQUIRE_ENABLE': 'true'}
    return tmp_path, env


def test_d1_launcher_and_scoped_stop_with_stubbed_ros_tmux(stub_repo):
    repo, env = stub_repo
    start = subprocess.run(['bash', str(repo / 'scripts/ons2_d1.sh'), '--map=empty'], env=env,
                           capture_output=True, text=True, timeout=20)
    assert start.returncode == 0, start.stdout + start.stderr
    calls = [json.loads(line) for line in (repo / 'calls.jsonl').read_text().splitlines()]
    text = json.dumps(calls)
    windows = ['map_server', 'navigation', 'mission', 'atomic', 'waypoint', 'health']
    assert [c for c in calls if c[:2] == ['tmux', 'set-option']] == [
        ['tmux', 'set-option', '-w', '-t', '=ons2_d1:=' + name, 'remain-on-exit', 'on']
        for name in windows
    ]
    assert 'profile:=' in text and 'bridge_namespace:=private_chassis' in text
    assert 'bridge_require_enable:=true' in text
    assert 'mission_manager' in text and 'atomic_move' in text and 'node_health_monitor' in text
    assert not any('odin' in c for c in calls if c[:2] == ['tmux', 'new-window'])
    assert 'network_cmd_node' not in text and 'jazzy' not in text and 'sw01' not in text
    stop = subprocess.run(['bash', str(repo / 'scripts/ons2_d1_stop.sh')], env=env,
                          capture_output=True, text=True, timeout=20)
    assert stop.returncode == 0, stop.stdout + stop.stderr
    assert not (repo / 'session').exists()
    text = (repo / 'calls.jsonl').read_text()
    assert '/private_chassis/user_command_node/enable' in text
    assert 'pkill' not in text


def test_tmux_stub_rejects_original_bare_session_window_option(stub_repo):
    repo, env = stub_repo
    (repo / 'session').write_text(json.dumps(['map_server']))
    proc = subprocess.run(['tmux', 'set-option', '-t', '=ons2_d1', 'remain-on-exit', 'on'],
                          env=env, capture_output=True, text=True, timeout=5)
    assert proc.returncode != 0 and 'no such window: =ons2_d1' in proc.stderr


def test_launcher_failure_before_navigation_skips_bridge_service(stub_repo):
    repo, env = stub_repo
    proc = subprocess.run(['bash', str(repo / 'scripts/ons2_d1.sh')],
                          env={**env, 'STUB_FAIL_WINDOW_OPTION': '1'},
                          capture_output=True, text=True, timeout=10)
    assert proc.returncode != 0 and 'Startup failed' in proc.stdout
    assert 'skipping bridge service wait' in proc.stdout
    assert not (repo / 'session').exists()
    calls = [json.loads(line) for line in (repo / 'calls.jsonl').read_text().splitlines()]
    assert not any(c[:3] == ['ros2', 'service', 'call'] for c in calls)


@pytest.mark.parametrize('windows', [['map_server'], ['map_server', 'navigation']])
def test_stop_tolerates_disappearing_owned_session(stub_repo, windows):
    repo, env = stub_repo
    (repo / 'session').write_text(json.dumps(windows))
    proc = subprocess.run(['bash', str(repo / 'scripts/ons2_d1_stop.sh')],
                          env={**env, 'STUB_DISAPPEAR_ON_LIST_PANES': '1'},
                          capture_output=True, text=True, timeout=10)
    assert proc.returncode == 0, proc.stdout + proc.stderr
    assert not proc.stderr and not (repo / 'session').exists()
    calls = [json.loads(line) for line in (repo / 'calls.jsonl').read_text().splitlines()]
    assert any(c[:3] == ['ros2', 'service', 'call'] for c in calls) == ('navigation' in windows)


def test_stop_preserves_unconfirmed_disable_warning(stub_repo):
    repo, env = stub_repo
    (repo / 'session').write_text(json.dumps(['navigation']))
    ros2 = repo / 'bin/ros2'
    ros2.write_text('#!/usr/bin/env bash\nexit 1\n')
    proc = subprocess.run(['bash', str(repo / 'scripts/ons2_d1_stop.sh')], env=env,
                          capture_output=True, text=True, timeout=10)
    assert proc.returncode == 0
    assert 'software-disable unconfirmed; use hardware e-stop' in proc.stdout
    assert not (repo / 'session').exists()


@pytest.mark.parametrize('include_navigation', [False, True])
def test_real_tmux_window_targets_and_scoped_stop(stub_repo, include_navigation):
    """Optional real tmux check: private socket, sleep panes and fake ROS only."""
    binary = os.environ.get('ONS2_TEST_TMUX') or shutil.which('tmux')
    if not binary:
        pytest.skip('tmux unavailable; set ONS2_TEST_TMUX to an extracted binary')
    repo, env = stub_repo
    script = (repo / 'scripts/ons2_d1.sh').read_text()
    window_function = script[script.index('window() {'):script.index('wait_match() {')]
    # A short private path avoids the Unix-domain socket length limit.
    with tempfile.TemporaryDirectory(prefix='ons2-tmux-') as socket_dir:
        env = {**env, 'TEST_TMUX': binary, 'TEST_SOCKET': socket_dir + '/socket'}
        env.pop('TMUX', None)
        (repo / 'bin/tmux').write_text(
            '#!/usr/bin/env bash\nexec "$TEST_TMUX" -S "$TEST_SOCKET" -f /dev/null "$@"\n')
        commands = '\n'.join([
            'set -euo pipefail',
            "trap 'tmux kill-server 2>/dev/null || true' EXIT",
            'SESSION=ons2_d1; SESSION_CREATED=0; ENV_PREFIX=true',
            'NAMESPACE=private_chassis; LOG_DIR="$D1_LOG_DIR"; mkdir -p "$LOG_DIR"',
            'log() { printf "%s\\n" "$*"; }',
            window_function,
            'tmux new-session -d -s ons2_d1_bag -n recorder "sleep 60"',
            'window map_server "exec sleep 60"',
            'if tmux set-option -t "=$SESSION" remain-on-exit on; then exit 1; fi',
            'window navigation "exec sleep 60"' if include_navigation else ':',
            'window health "exec sleep 60"',
            'tmux list-windows -t "=$SESSION" -F "#{window_name}"',
            'for name in map_server health; do tmux show-options -w -v -t "=${SESSION}:=${name}" remain-on-exit; done',
            'bash scripts/ons2_d1_stop.sh',
            'if tmux has-session -t "=$SESSION" 2>/dev/null; then exit 1; fi',
            'tmux has-session -t =ons2_d1_bag',
        ])
        try:
            proc = subprocess.run(['bash', '-c', commands], env=env, cwd=repo,
                                  capture_output=True, text=True, timeout=15)
        finally:
            # Also clean up if subprocess timeout kills the shell before its EXIT trap.
            subprocess.run([binary, '-S', env['TEST_SOCKET'], 'kill-server'],
                           env=env, capture_output=True, timeout=5)
        assert proc.returncode == 0, proc.stdout + proc.stderr
        assert proc.stdout.splitlines().count('on') == 2
        assert proc.stderr.strip() == 'no such window: =ons2_d1'
        assert ('skipping bridge service wait' in proc.stdout) == (not include_navigation)


def test_launcher_missing_map_fails_before_creating_session(stub_repo):
    repo, env = stub_repo
    proc = subprocess.run(['bash', str(repo / 'scripts/ons2_d1.sh'), '--map=missing'], env=env,
                          capture_output=True, text=True, timeout=10)
    assert proc.returncode != 0 and not (repo / 'session').exists()


def test_launcher_refuses_existing_action_before_creating_session(stub_repo):
    repo, env = stub_repo
    proc = subprocess.run(['bash', str(repo / 'scripts/ons2_d1.sh')],
                          env={**env, 'STUB_EXISTING_NAV': '1'}, capture_output=True, text=True, timeout=10)
    assert proc.returncode != 0 and 'already exists' in proc.stderr
    assert not (repo / 'session').exists()


def test_manual_takeover_refuses_unconfirmed_pause():
    nav = NavigationAndTeleopController(require_chassis_gate=True,
        call_service_fn=lambda name: (False, 'not ready'))
    nav.update_chassis_enabled(True)
    assert not nav.set_teleop_takeover(True)['ok']
    assert not nav.teleop_active


def test_d1_mission_does_not_bypass_closed_gate(runtime):
    hub = MonitorStateHub(runtime=runtime)
    missions = []
    hub.bind(call_trigger=lambda n: (True, 'ok'), publish_cmd_vel=lambda *a: None,
             publish_neupan_stop=lambda: None, publish_estop=lambda a: None,
             subscribe_image=lambda: None, unsubscribe_image=lambda: None,
             start_mission=lambda *a: (missions.append(a) or (True, 'ok', 'fake')))
    assert not hub.mission.start([{'x': 1, 'y': 2}])['ok']
    assert not hub.mission.command('return_home')['ok']
    assert not missions
    hub.nav.update_chassis_enabled(True)
    assert hub.mission.start([{'x': 1, 'y': 2}])['ok']


def test_gate_disconnect_clears_manual_velocity_before_reconnect():
    sent = []
    nav = NavigationAndTeleopController(require_chassis_gate=True,
        call_service_fn=lambda name: (True, 'ok'),
        publish_cmd_vel_fn=lambda *v: sent.append(v))
    nav.update_chassis_enabled(True)
    assert nav.set_teleop_takeover(True, now=100)['ok']
    nav.set_teleop_velocity(.1, -.1, .2, now=100)
    nav.update_chassis_enabled(None)
    nav.tick(now=100.1)
    assert sent[-1] == (0., 0., 0.)
    nav.update_chassis_enabled(True)
    nav.tick(now=100.2)
    assert sent[-1] == (0., 0., 0.)


def test_releasing_manual_control_reports_resume_service_failure():
    nav = NavigationAndTeleopController(require_chassis_gate=True,
        call_service_fn=lambda name: (name.endswith('/pause'), 'fake service'))
    nav.update_chassis_enabled(True)
    assert nav.set_teleop_takeover(True)['ok']
    result = nav.set_teleop_takeover(False, resume_navigation=True)
    assert not result['ok'] and not result['teleop_active']
    assert '失败' in result['message']


def test_legacy_cli_default_preserves_original_sw01_service(monkeypatch):
    monkeypatch.delenv('ONS2_ROBOT', raising=False)
    assert parse_args([]).robot == 'sw01'
    monkeypatch.setenv('ONS2_ROBOT', 'd1')
    assert parse_args([]).robot == 'd1'
    assert parse_args(['--robot', 'sw01']).robot == 'sw01'


def test_d1h_geometry_and_neupan_profile(monkeypatch):
    import yaml
    monkeypatch.syspath_prepend(str(ROOT / 'scripts/lib'))
    from robot_profile import (
        footprint_parameters, load_profile, neupan_config_path, sensor_mount_config,
    )
    d1 = load_profile(ROOT / 'robots/d1/robot.yaml')
    profile = load_profile(ROOT / 'robots/d1h/robot.yaml')
    footprint = footprint_parameters(profile)
    assert footprint['footprint_length_m'] == footprint_parameters(d1)['footprint_length_m'] / 2
    assert sensor_mount_config(profile)['x'] == -0.12
    cfg = Path(neupan_config_path(profile))
    planner = yaml.safe_load((cfg.parent / yaml.safe_load(cfg.read_text())['planner_config_file']).read_text())
    assert planner['robot']['length'] == footprint['footprint_length_m'] == 0.375
    assert planner['robot']['width'] == footprint['footprint_width_m'] == 0.50
    assert planner['ref_speed'] == 0.5
    assert planner['pan']['dune_use_analytic'] is True


def test_d1h_web_start_selects_profile(stub_repo, monkeypatch):
    repo, env = stub_repo
    shutil.copytree(ROOT / 'robots/d1h', repo / 'robots/d1h')
    monkeypatch.setenv('D1_VARIANT', 'd1h')
    runtime = RobotRuntime.resolve(str(repo), 'd1', 'private_chassis')
    assert runtime.session == 'ons2_d1'
    start = subprocess.run(['bash', str(repo / 'scripts/ons2_d1.sh'), '--map=empty'],
                           env={**env, 'D1_VARIANT': 'd1h'}, capture_output=True, text=True, timeout=20)
    assert start.returncode == 0, start.stdout + start.stderr
    calls = (repo / 'calls.jsonl').read_text()
    assert 'robots/d1h/robot.yaml' in calls and 'robots/d1/robot.yaml' not in calls
    assert 'bridge_require_enable:=true' in calls


def test_d1_variant_typo_rejected(monkeypatch):
    monkeypatch.setenv('D1_VARIANT', 'd1hh')
    with pytest.raises(ValueError, match='D1_VARIANT'):
        RobotRuntime.resolve(str(ROOT), 'd1')
    result = subprocess.run(['bash', str(ROOT / 'scripts/ons2_d1.sh'), '--help'], capture_output=True)
    assert result.returncode != 0 and b'D1_VARIANT' in result.stderr
