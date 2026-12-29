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

"""Launch file for neupan_ros (ROS 2).

Environment variables:
  - PYTHONPATH must include <repo>/NeuPAN (neupan package and ros2_shim adapter)
  - NEUPAN_ROS_CONFIG selects the planner YAML config (e.g. robots/sw01/neupan/config.yaml)
"""

import importlib.util
import os

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _tf_target_frames(config_file):
    """Resolve exactly the same wrapper YAML as the core, without importing torch."""
    upstream = os.environ.get('NEUPAN_UPSTREAM_ROS_FILE', '').strip()
    if upstream:
        config_dir = os.path.join(os.path.dirname(upstream), 'configs')
    else:
        spec = importlib.util.find_spec('neupan')
        config_dir = (os.path.join(os.path.dirname(spec.origin), 'ros', 'configs')
                      if spec and spec.origin else None)
    if config_file:
        if not os.path.isabs(config_file) and config_dir is None:
            raise RuntimeError('Cannot resolve relative NeuPAN config without its upstream source')
        path = config_file if os.path.isabs(config_file) else os.path.join(config_dir, config_file)
    else:
        path = os.path.join(config_dir, 'config.yaml') if config_dir else None
    if path is None:
        raise RuntimeError('Cannot locate the default NeuPAN wrapper config')
    with open(path, encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    frames = config.get('frame') if isinstance(config, dict) else None
    if not isinstance(frames, dict) or any(key not in frames for key in ('map', 'base', 'lidar')):
        raise ValueError('NeuPAN config must define map/base/lidar frames')
    targets = [frames[key] for key in ('map', 'base', 'lidar')]
    if any(not isinstance(frame, str) or not frame.strip().strip('/') for frame in targets):
        raise ValueError('NeuPAN map/base/lidar frames must be non-empty strings')
    return targets


def _launch_nodes(context, *args, **kwargs):
    config = LaunchConfiguration('config_file').perform(context).strip()
    sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    relay = Node(
        package='neupan_ros', executable='tf_relay_node', name='neupan_tf_relay',
        output='screen', respawn=True, respawn_delay=1.0,
        parameters=[{'target_frames': _tf_target_frames(config)}, sim_time],
    )
    core = Node(
        package='neupan_ros', executable='neupan_action_node.py', name='neupan_node',
        output='screen', respawn=True, respawn_delay=3.0,
        additional_env={'NEUPAN_ROS_CONFIG': config},
        parameters=[{
            'navigation_mode': LaunchConfiguration('navigation_mode'),
            'periodic_replan_sec': LaunchConfiguration('periodic_replan_sec'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }],
        # Only NeuPAN's dynamic TF stream is filtered. Other nodes, chassis TF,
        # static transforms, sensor timing and freshness guards are untouched.
        remappings=[('/tf', '/neupan/tf')],
    )
    return [relay, core]


def generate_launch_description():
    declare_config = DeclareLaunchArgument(
        'config_file', default_value=os.environ.get('NEUPAN_ROS_CONFIG', ''),
        description='Absolute path to robots/<robot>/neupan/config.yaml')
    declare_mode = DeclareLaunchArgument(
        'navigation_mode', default_value=os.environ.get('NAVIGATION_MODE', 'escape'),
        description='escape | replan_periodic | neupan_only')
    declare_periodic = DeclareLaunchArgument(
        'periodic_replan_sec', default_value=os.environ.get('PERIODIC_REPLAN_SEC', '2.0'))
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false',
        description='Use simulation clock (/clock)')

    return LaunchDescription([
        declare_config, declare_mode, declare_periodic, declare_use_sim_time,
        OpaqueFunction(function=_launch_nodes)])
