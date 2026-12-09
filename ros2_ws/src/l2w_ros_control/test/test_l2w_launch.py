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

"""Profile -> launch contract for the L2-W bridge skeleton."""

import importlib.util
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / 'scripts' / 'lib'))

import robot_profile  # noqa: E402

PROFILE = REPO / 'robots' / 'l2w' / 'robot.yaml'
LAUNCH_FILE = REPO / 'ros2_ws' / 'src' / 'l2w_ros_control' / 'launch' / 'l2w_control.launch.py'


def _load_launch_module():
    spec = importlib.util.spec_from_file_location('l2w_control_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_profile_sets_every_declared_bridge_argument():
    profile = robot_profile.load_profile(PROFILE)
    args = robot_profile.bridge_launch_arguments(profile, 'ros2')
    module = _load_launch_module()
    assert set(args) == set(module.BRIDGE_PARAMETERS)
    assert args['backend'] == 'mock'
    assert args['device_type'] == 'L2'
    assert args['udp_port'] == '8082'
    assert args['ws_port'] == '8081'
    assert args['publish_tf'] == 'true'
    assert args['odom_topic'] == '/l2w/odometry'
    assert args['move_rate_hz'] == '20.0'


def test_launch_arguments_are_typed_for_the_node():
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    module = _load_launch_module()
    ctx = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if isinstance(entity, DeclareLaunchArgument):
            entity.visit(ctx)
    params = module.typed_parameters(ctx)
    assert params['udp_port'] == 8082 and isinstance(params['udp_port'], int)
    assert params['control_rate'] == 50.0 and isinstance(params['control_rate'], float)
    assert params['publish_tf'] is True
    assert params['backend'] == 'mock'


def test_base_model_and_documented_capabilities_are_explicit():
    profile = robot_profile.load_profile(PROFILE)
    assert profile['l2w']['target_model'] == 'L2-W'
    assert profile['l2w']['model_code'] == 'ZSXG07'
    assert profile['l2w']['sensor_profile_scope'] == 'base_only'
    assert profile['l2w']['device_type_expected'] == 'L2'
    assert profile['l2w']['device_type_confirmed'] is False
    assert profile['l2w']['firmware_compatibility'] == 'unverified'
    assert profile['l2w']['docs']['fetched'] == '2026-12-09'

    sensors = profile['sensors']
    assert sensors['status'] == 'documented_base_only'
    assert sensors['runtime'] == 'unconfirmed'
    assert sensors['stereo_camera']['present'] is True
    assert sensors['imu']['present'] is True
    assert sensors['fill_light']['present'] is True
    assert sensors['forward_camera']['present'] is True
    assert sensors['forward_camera']['interface'] == 'unknown'
    for key in ('surround_camera', 'lidar_3d', 'gps_rtk', 'microphone_speaker',
                'hard_emergency_stop'):
        assert sensors[key]['present'] is False
    assert sensors['dino_v3'] == 'unconfigured'
    assert robot_profile.terrain_recognizer_spec(profile)['backend'] == ''


def test_bridge_selected_through_profile_path():
    profile = robot_profile.load_profile(PROFILE)
    package, launch = robot_profile.bridge_launch_file(profile, 'ros2')
    assert package == 'l2w_ros_control'
    assert launch == 'l2w_control.launch.py'
