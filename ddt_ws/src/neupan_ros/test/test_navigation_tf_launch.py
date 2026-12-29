"""Launch contract checks; no DDS participants or motion commands are created."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

pytest.importorskip('launch_ros')
from launch import LaunchContext

ROOT = Path(__file__).resolve().parents[4]
SPEC = importlib.util.spec_from_file_location(
    'neupan_tf_launch_under_test', Path(__file__).resolve().parents[1] / 'launch/neupan_ros.launch.py')
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


def _config(path, frames):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(yaml.safe_dump({'frame': frames}))
    return str(path)


def test_d1_frame_targets():
    assert MODULE._tf_target_frames(str(ROOT / 'robots/d1/neupan/config.yaml')) == [
        'map', 'base_link', 'odin1_base_link']


def test_custom_absolute_frame_targets(tmp_path):
    path = _config(tmp_path / 'custom.yaml', {'map': '/robot/map', 'base': 'robot/base', 'lidar': 'sensor'})
    assert MODULE._tf_target_frames(path) == ['/robot/map', 'robot/base', 'sensor']


def test_relative_and_default_config_match_upstream(tmp_path, monkeypatch):
    upstream = tmp_path / 'source/neupan_ros.py'
    monkeypatch.setenv('NEUPAN_UPSTREAM_ROS_FILE', str(upstream))
    frames = {'map': 'world', 'base': 'platform', 'lidar': 'laser'}
    _config(tmp_path / 'source/configs/custom.yaml', frames)
    _config(tmp_path / 'source/configs/config.yaml', frames)
    assert MODULE._tf_target_frames('custom.yaml') == ['world', 'platform', 'laser']
    assert MODULE._tf_target_frames('') == ['world', 'platform', 'laser']


def test_package_default_without_upstream_override(tmp_path, monkeypatch):
    monkeypatch.delenv('NEUPAN_UPSTREAM_ROS_FILE', raising=False)
    monkeypatch.setattr(MODULE.importlib.util, 'find_spec', lambda name: SimpleNamespace(
        origin=str(tmp_path / 'neupan/__init__.py')))
    _config(tmp_path / 'neupan/ros/configs/config.yaml', {'map': 'm', 'base': 'b', 'lidar': 's'})
    assert MODULE._tf_target_frames('') == ['m', 'b', 's']


def test_missing_explicit_config_fails(tmp_path):
    with pytest.raises(FileNotFoundError):
        MODULE._tf_target_frames(str(tmp_path / 'missing.yaml'))


@pytest.mark.parametrize('frames', [None, {}, {'map': 'map'},
    {'map': '', 'base': 'base', 'lidar': 'lidar'},
    {'map': ' / ', 'base': 'base', 'lidar': 'lidar'},
    {'map': 'map', 'base': 123, 'lidar': 'lidar'}])
def test_invalid_frame_config_fails(tmp_path, frames):
    with pytest.raises(ValueError):
        MODULE._tf_target_frames(_config(tmp_path / 'bad.yaml', frames))


def test_only_core_dynamic_tf_is_remapped(monkeypatch):
    # Capture Node keyword arguments instead of starting launch or any ROS process.
    monkeypatch.setattr(MODULE, 'Node', lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(
        config_file=str(ROOT / 'robots/d1/neupan/config.yaml'), use_sim_time='false',
        navigation_mode='replan_periodic', periodic_replan_sec='2.0')
    relay, core = MODULE._launch_nodes(context)
    assert relay['executable'] == 'tf_relay_node'
    assert relay['parameters'][0]['target_frames'] == ['map', 'base_link', 'odin1_base_link']
    assert 'remappings' not in relay
    assert core['remappings'] == [('/tf', '/neupan/tf')]
    assert core['additional_env']['NEUPAN_ROS_CONFIG'] == context.launch_configurations['config_file']
    assert core['parameters'][0]['navigation_mode'].perform(context) == 'replan_periodic'
