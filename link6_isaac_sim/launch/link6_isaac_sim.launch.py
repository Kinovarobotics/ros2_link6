# Copyright (c) 2026 Kinova inc.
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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import xacro

from link6_isaac_sim import launch_utils


def launch_setup(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    # First, so that nothing is started if Isaac Sim is not installed
    isaac_sim_python = launch_utils.find_isaac_sim_python(argument('isaac_sim_path'))

    namespace = argument('namespace').strip('/')
    topics = f'/{namespace}/isaac_' if namespace else '/isaac_'
    robot_description = xacro.process_file(
        os.path.join(get_package_share_directory('link6_description'), 'urdf', 'link6.urdf.xacro'),
        mappings={
            'prefix': argument('prefix'),
            'gripper': argument('gripper'),
            'calibration_file': argument('calibration_file'),
            'initial_positions_file': argument('initial_positions_file'),
            'sim_isaac': 'true',
            'isaac_joint_commands': topics + 'joint_commands',
            'isaac_gripper_commands': topics + 'gripper_commands',
            'isaac_joint_states': topics + 'joint_states',
        }).toxml()
    controllers_file = os.path.join(
        get_package_share_directory('link6_control'), 'config', 'kortex3_sim_controllers.yaml')

    return launch_utils.isaac_sim_actions(
        robot_description, isaac_sim_python, headless=argument('gui') == 'false',
    ) + launch_utils.arm_control_actions(
        robot_description, controllers_file, namespace=namespace, prefix=argument('prefix'))


def generate_launch_description():
    config = os.path.join(get_package_share_directory('link6_description'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'gripper', default_value='', choices=['', 'robotiq_2f_85', 'robotiq_2f_140'],
            description='Gripper attached to the arm (empty for no gripper).'),
        DeclareLaunchArgument(
            'calibration_file', default_value=os.path.join(config, 'default_calibration.yaml'),
            description='Robot-specific calibration YAML file.'),
        DeclareLaunchArgument(
            'initial_positions_file', default_value=os.path.join(config, 'initial_positions.yaml'),
            description='YAML file with the initial positions of the joints.'),
        DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false'],
            description='Whether to show the Isaac Sim GUI.'),
        DeclareLaunchArgument(
            'isaac_sim_path', default_value='',
            description='Isaac Sim directory. Default: from the ISAACSIM_PYTHON_EXE or '
                        'ISAACSIM_PATH environment variables.'),
        DeclareLaunchArgument(
            'prefix', default_value='', description='Prefix of the joints and links.'),
        DeclareLaunchArgument(
            'namespace', default_value='', description='Namespace of the nodes and topics.'),
        OpaqueFunction(function=launch_setup),
    ])
