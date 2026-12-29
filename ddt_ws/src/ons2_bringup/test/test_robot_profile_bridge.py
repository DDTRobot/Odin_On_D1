# Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#   http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Bridge launch-argument merge rules of scripts/lib/robot_profile.py."""

import importlib.util
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / 'scripts' / 'lib'))

import robot_profile  # noqa: E402


def _profile(**bridge):
    return {'bridge': bridge}


def test_runtime_overrides_native_and_common():
    args = robot_profile.bridge_launch_arguments(_profile(
        common={'cmd_vel_topic': '/a', 'cmd_vel_timeout': 0.5},
        native={'cmd_vel_timeout': 0.4, 'auth_timeout': 300},
        ros2={'package': 'p', 'launch': 'l.launch.py', 'auth_timeout': 200, 'cmd_vel_topic': '/b'},
    ), 'ros2')
    assert args == {'cmd_vel_topic': '/b', 'cmd_vel_timeout': '0.4', 'auth_timeout': '200'}


def test_values_are_formatted_for_launch():
    args = robot_profile.bridge_launch_arguments(_profile(native={
        'require_enable': True, 'auto_enter_move_mode': False,
        'control_rate': 50.0, 'sdk_timeout': 10000,
    }), 'ros2')
    assert args == {'require_enable': 'true', 'auto_enter_move_mode': 'false',
                    'control_rate': '50.0', 'sdk_timeout': '10000'}


def test_nested_and_empty_values_are_skipped():
    args = robot_profile.bridge_launch_arguments(_profile(native={
        'connection': {'robot_ip': '192.168.5.2'}, 'ids': [1, 2], 'unset': None, 'rate': 1,
    }), 'ros2')
    assert args == {'rate': '1'}


def _d1_launch_module():
    launch_file = (REPO / 'ddt_ws' / 'src' / 'd1_ros_control' / 'user_command'
                   / 'launch' / 'user_command.launch.py')
    spec = importlib.util.spec_from_file_location('d1_control_launch', launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_d1_profile_matches_current_bridge_launch():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.utilities import evaluate_parameters

    profile = robot_profile.load_profile(REPO / 'robots' / 'd1' / 'robot.yaml')
    args = robot_profile.bridge_launch_arguments(profile, 'ros2')
    module = _d1_launch_module()
    description = module.generate_launch_description()
    declared = {entity.name for entity in description.entities
                if isinstance(entity, DeclareLaunchArgument)}
    assert set(args) <= declared
    assert {'max_linear_vel', 'max_angular_vel', 'cmd_vel_timeout',
            'control_rate', 'require_enable', 'command_topic'} <= set(args)
    assert robot_profile.bridge_launch_file(profile, 'ros2') == (
        'user_command', 'user_command.launch.py')
    ctx = LaunchContext()
    ctx.launch_configurations.update(args)
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(ctx)
    parameters = module.typed_parameters(ctx)
    assert parameters['cmd_vel_topic'] == '/cmd_vel'
    assert parameters['command_topic'] == 'command/user_command'
    assert 'namespace' not in args  # Preserve serial-derived node namespace.
    assert parameters['max_linear_vel'] == parameters['max_angular_vel'] == 1.0
    assert parameters['cmd_vel_timeout'] == 0.5
    assert parameters['control_rate'] == 50.0
    assert parameters['require_enable'] is False
    assert parameters['web_cmd_vel_topic'] == ''
    # Ensure typed values actually reach the Node, not just declared launch arguments.
    node = module._launch_bridge(ctx)[0]
    effective = evaluate_parameters(ctx, node._Node__parameters)[-1]
    assert effective == parameters


def test_d1_profile_output_resolves_under_chassis_namespace():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch_ros.utilities import evaluate_parameters
    from rclpy.expand_topic_name import expand_topic_name

    profile = robot_profile.load_profile(REPO / 'robots' / 'd1' / 'robot.yaml')
    args = robot_profile.bridge_launch_arguments(profile, 'ros2')
    module = _d1_launch_module()
    # Both the package default and robot profile publish directly to the chassis.
    direct_topic = module.BRIDGE_PARAMETERS['command_topic'][1]
    assert args['command_topic'] == direct_topic == 'command/user_command'
    for namespace in ('d1', 'd15041423', 'pc_bridge_test'):
        ctx = LaunchContext()
        ctx.launch_configurations.update({**args, 'namespace': namespace})
        for entity in module.generate_launch_description().entities:
            if isinstance(entity, DeclareLaunchArgument):
                entity.visit(ctx)
        node = module._launch_bridge(ctx)[0]
        effective = evaluate_parameters(ctx, node._Node__parameters)[-1]
        assert effective == module.typed_parameters(ctx)
        assert effective['command_topic'] == direct_topic
        assert expand_topic_name(effective['command_topic'], 'user_command_node',
                                 '/' + namespace) == (
            '/' + namespace + '/command/user_command')


def test_d1_launch_yaml_defaults_and_typed_overrides():
    import pytest
    import yaml
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    module = _d1_launch_module()
    defaults_file = (REPO / 'ddt_ws' / 'src' / 'd1_ros_control' / 'user_command'
                     / 'config' / 'param.yaml')
    defaults = yaml.safe_load(defaults_file.read_text())['/**']['ros__parameters']
    assert defaults == {name: value for name, (_, value) in module.BRIDGE_PARAMETERS.items()}
    ctx = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(ctx)
    ctx.launch_configurations.update({
        'control_rate': '50', 'max_linear_vel': '1', 'require_enable': 'true',
        'namespace': 'private_d1_test', 'command_topic': 'private_output',
    })
    parameters = module.typed_parameters(ctx)
    assert type(parameters['control_rate']) is float
    assert type(parameters['max_linear_vel']) is float
    assert parameters['require_enable'] is True
    assert parameters['command_topic'] == 'private_output'
    ctx.launch_configurations['require_enable'] = 'perhaps'
    with pytest.raises(ValueError, match='expected a boolean'):
        module.typed_parameters(ctx)


def test_ros1_bringup_only_receives_the_bridge_topic():
    profile = robot_profile.load_profile(REPO / 'robots' / 'dobot_lumo' / 'robot.yaml')
    args = robot_profile.ros1_bringup_arguments(profile)
    assert args['bridge_cmd_vel_topic'] == '/cmd_vel'
    assert 'cmd_vel_decay_window' not in args
    assert 'dry_run' not in args


def test_bringup_launches_cloud_filter_on_by_default_and_wires_pc_to_scan(tmp_path):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument
    from launch.utilities import perform_substitutions
    from launch_ros.actions import Node

    bringup_file = Path(__file__).resolve().parents[1] / 'launch' / 'bringup.launch.py'
    spec = importlib.util.spec_from_file_location('ons2_bringup_launch', bringup_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    ctx = LaunchContext()
    # Geometry is a test fixture only, not measured D1 calibration.
    import yaml
    fixture = yaml.safe_load((REPO / 'robots' / '_template' / 'robot.yaml').read_text())
    fixture['bridge'] = {'ros2': {'package': 'user_command', 'launch': 'user_command.launch.py'}}
    profile_file = tmp_path / 'robot.yaml'
    profile_file.write_text(yaml.safe_dump(fixture))
    ctx.launch_configurations['profile'] = str(profile_file)
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(ctx)

    actions = module._include_profile_nodes(ctx)
    nodes = {
        getattr(action, '_Node__node_name', None): action
        for action in actions if isinstance(action, Node)
    }
    assert 'odin_cloud_temporal_filter' in nodes, 'Cloud filter node missing from default bringup'
    assert 'pc_to_scan' in nodes

    _eval = lambda v: v if isinstance(v, str) else perform_substitutions(ctx, v)
    cloud_filter = nodes['odin_cloud_temporal_filter']
    pc_to_scan = nodes['pc_to_scan']
    assert _eval(cloud_filter._Node__node_executable) == 'odin_slam_temporal_filter.py'
    remaps = {
        _eval(src): _eval(dst)
        for src, dst in (pc_to_scan._Node__remappings or ())
    }
    assert remaps.get('cloud_in') == '/odin1/cloud_filtered'
    for node in (cloud_filter, pc_to_scan):
        raw_env = getattr(node, 'additional_env', None) or ()
        env = {
            _eval(k): _eval(v)
            for k, v in (raw_env.items() if isinstance(raw_env, dict) else raw_env)
        }
        assert env.get('FASTRTPS_DEFAULT_PROFILES_FILE', '').endswith('odin_cloud_filter_fastdds.xml')


def test_d1_web_bringup_overrides_only_namespace_and_startup_gate():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription

    path = Path(__file__).resolve().parents[1] / 'launch' / 'bringup.launch.py'
    spec = importlib.util.spec_from_file_location('d1_web_bringup', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    ctx = LaunchContext()
    ctx.launch_configurations['profile'] = str(REPO / 'robots/d1/robot.yaml')
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(ctx)
    ctx.launch_configurations.update({'bridge_namespace': 'private_web_chassis',
                                     'bridge_require_enable': 'true'})
    actions = module._include_profile_nodes(ctx)
    bridge_args = [dict(action.launch_arguments) for action in actions
                   if isinstance(action, IncludeLaunchDescription)
                   and 'command_topic' in dict(action.launch_arguments)]
    assert len(bridge_args) == 1
    assert bridge_args[0]['namespace'] == 'private_web_chassis'
    assert bridge_args[0]['require_enable'] == 'true'
    assert bridge_args[0]['command_topic'] == 'command/user_command'
    assert bridge_args[0]['cmd_vel_topic'] == '/cmd_vel'
