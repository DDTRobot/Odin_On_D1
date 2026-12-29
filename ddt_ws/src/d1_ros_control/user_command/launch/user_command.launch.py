#!/usr/bin/python3
#
# Copyright (c) 2023 Direct Drive Technology Co., Ltd. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""SW01-style velocity policy with D1 UserCommand transport (ROS 2 Humble)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Explicit types also allow CLI values like control_rate:=50 to become a double.
BRIDGE_PARAMETERS = {
    'cmd_vel_topic': (str, '/cmd_vel'),
    'web_cmd_vel_topic': (str, ''),
    'command_topic': (str, 'command/user_command'),
    'max_linear_vel': (float, 1.0),
    'max_angular_vel': (float, 1.0),
    'cmd_vel_timeout': (float, 0.5),
    'cmd_vel_decay_window': (float, 0.0),
    'control_rate': (float, 50.0),
    'require_enable': (bool, False),
    'body_height': (float, 0.2),
}


def default_namespace():
    """Preserve the D1 driver's serial-derived namespace, with d1 as fallback."""
    try:
        with open('/proc/device-tree/serial-number', encoding='utf-8') as serial_file:
            suffix = serial_file.read().strip().replace('\x00', '')[6:]
        return 'd1' + suffix
    except (OSError, UnicodeError):
        return 'd1'


def typed_parameters(context):
    values = {}
    for name, (kind, _) in BRIDGE_PARAMETERS.items():
        text = LaunchConfiguration(name).perform(context)
        if kind is bool:
            word = text.strip().lower()
            if word not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
                raise ValueError(f'{name}: expected a boolean, got {text!r}')
            values[name] = word in ('true', '1', 'yes', 'on')
        else:
            values[name] = kind(text)
    return values


def _launch_bridge(context, *args, **kwargs):
    config = os.path.join(get_package_share_directory('user_command'), 'config', 'param.yaml')
    return [Node(
        package='user_command',
        executable='user_command_node',
        name='user_command_node',
        namespace=LaunchConfiguration('namespace').perform(context),
        output='screen',
        parameters=[config, typed_parameters(context)],
    )]


def generate_launch_description():
    arguments = [DeclareLaunchArgument(
        'namespace', default_value=default_namespace(),
        description='D1 namespace; relative command_topic resolves under this namespace')]
    for name, (kind, default) in BRIDGE_PARAMETERS.items():
        text = ('true' if default else 'false') if kind is bool else str(default)
        arguments.append(DeclareLaunchArgument(name, default_value=text))
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch_bridge)])
