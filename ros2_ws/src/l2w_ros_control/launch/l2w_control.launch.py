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

"""Launch file for l2w_ros_control (ROS 2).

Every bridge parameter is a launch argument; ons2_bringup fills them from
robots/l2w/robot.yaml (bridge.common -> bridge.native -> bridge.ros2).

Default `backend:=mock` publishes synthetic 50 Hz McData so the odometry/TF
chain can be checked without a robot. `backend:=vendor` requires the Genisom L2
adapter to be compiled in (see src/vendor/README.md) and a host/IP.
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# name -> (type, default). Launch arguments are strings; they are converted to
# these types so the node's typed declare_parameter() calls accept them.
BRIDGE_PARAMETERS = {
    'backend': (str, os.environ.get('L2W_BACKEND', 'mock')),
    'host': (str, os.environ.get('L2W_ROBOT_IP', '')),
    'udp_port': (int, 8082),
    'ws_port': (int, 8081),
    'device_type': (str, 'L2'),
    'cmd_vel_topic': (str, '/cmd_vel'),
    'odom_topic': (str, '/l2w/odometry'),
    'odom_frame': (str, 'odom'),
    'base_frame': (str, 'base_link'),
    'publish_tf': (bool, True),
    'control_rate': (float, 50.0),
    'publish_rate': (float, 1.0),
    'max_linear_vel': (float, 0.6),
    'max_angular_vel': (float, 0.8),
    'cmd_vel_timeout': (float, 0.5),
    'state_timeout': (float, 1.0),
    'sdk_timeout': (int, 2000),
    'auto_stand': (bool, True),
    'require_control': (bool, True),
    'mc_rate_hz': (int, 50),
    'move_rate_hz': (float, 20.0),
}

_DESCRIPTIONS = {
    'backend': 'mock (synthetic loopback) or vendor (compiled Genisom L2 adapter)',
    'host': 'Robot IP for backend:=vendor; falls back to $L2W_ROBOT_IP',
    'odom_topic': 'nav_msgs/Odometry topic (vendor world frame, unanchored)',
    'publish_tf': 'Broadcast odom -> base_link from McData (dead reckoning only)',
    'state_timeout': 'McData staleness window; odometry and motion stop after it',
    'move_rate_hz': 'MoveVelocity cadence (vendor: 10-20 Hz); 0 sends every control step',
}

_TRUE_WORDS = ('true', '1', 'yes', 'on')
_FALSE_WORDS = ('false', '0', 'no', 'off')


def _to_bool(name, text):
    word = text.lower()
    if word in _TRUE_WORDS:
        return True
    if word in _FALSE_WORDS:
        return False
    raise ValueError(f'{name}: expected a boolean, got {text!r}')


def _to_int(name, text):
    try:
        return int(text, 0)
    except ValueError:
        number = float(text)
        if not number.is_integer():
            raise ValueError(f'{name}: expected an integer, got {text!r}') from None
        return int(number)


def _convert(name, kind, value):
    text = str(value).strip()
    if kind is bool:
        return _to_bool(name, text)
    if kind is int:
        return _to_int(name, text)
    if kind is float:
        return float(text)
    return text


def typed_parameters(context):
    return {
        name: _convert(name, kind, LaunchConfiguration(name).perform(context))
        for name, (kind, _) in BRIDGE_PARAMETERS.items()
    }


def _launch_bridge(context, *args, **kwargs):
    return [Node(
        package='l2w_ros_control',
        executable='l2w_bridge',
        name='l2w_bridge',
        output='screen',
        respawn=True,
        respawn_delay=3.0,
        parameters=[typed_parameters(context)],
    )]


def _default_text(kind, default):
    if kind is bool:
        return 'true' if default else 'false'
    return str(default)


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument(
            name, default_value=_default_text(kind, default),
            description=_DESCRIPTIONS.get(name, f'l2w_bridge parameter ({kind.__name__})'))
        for name, (kind, default) in BRIDGE_PARAMETERS.items()
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch_bridge)])
