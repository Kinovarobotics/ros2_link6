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

"""Building blocks of launch files simulating a robot in Isaac Sim."""

import os
import shutil
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch.actions import ExecuteProcess, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

from link6_isaac_sim import controllers
from link6_isaac_sim.urdf_utils import (
    adapt_to_hardware_interface, parse_topic_based_systems, resolve_package_uris)


def find_isaac_sim_python(isaac_sim_path=''):
    """
    Return the path of the Python interpreter of Isaac Sim.

    It is searched in isaac_sim_path, then in the ISAACSIM_PYTHON_EXE and ISAACSIM_PATH
    environment variables.
    """
    candidates = [
        ('isaac_sim_path launch argument', isaac_sim_path and _python_sh(isaac_sim_path)),
        ('ISAACSIM_PYTHON_EXE', os.environ.get('ISAACSIM_PYTHON_EXE')),
        ('ISAACSIM_PATH', os.environ.get('ISAACSIM_PATH') and
         _python_sh(os.environ['ISAACSIM_PATH'])),
    ]
    for source, path in candidates:
        if not path:
            continue
        if os.path.isfile(path) and os.access(path, os.X_OK):
            return path
        raise RuntimeError(f'Isaac Sim not found: {path} does not exist (from {source}).')
    raise RuntimeError(
        'Isaac Sim not found. Install it, then set the ISAACSIM_PATH environment variable or the '
        'isaac_sim_path launch argument to its directory. See the README of link6_isaac_sim.')


def _python_sh(isaac_sim_path):
    return os.path.join(os.path.expanduser(isaac_sim_path), 'python.sh')


def isaac_sim_actions(robot_description, isaac_sim_python, headless=False):
    """Run Isaac Sim with a robot on a ground plane. The launch is stopped when it exits."""
    directory, cleanup = _temporary_directory()
    urdf_path = os.path.join(directory, 'robot.urdf')
    with open(urdf_path, 'w', encoding='utf-8') as file:
        file.write(resolve_package_uris(robot_description, get_package_share_directory))

    runner = os.path.join(
        get_package_prefix('link6_isaac_sim'), 'lib', 'link6_isaac_sim', 'run_isaac_sim.py')
    arguments = ['--urdf', urdf_path] + (['--headless'] if headless else [])
    return [
        # Not a Node: Isaac Sim does not accept ROS arguments
        ExecuteProcess(
            cmd=[runner, isaac_sim_python, 'link6_isaac_sim.simulation'] + arguments,
            name='isaac_sim',
            output='screen',
            # Time to close Isaac Sim properly
            sigterm_timeout='20',
            on_exit=Shutdown(reason='Isaac Sim was closed'),
        ),
        cleanup,
    ]


def arm_control_actions(robot_description, controllers_file, namespace='', prefix=''):
    """
    Run robot_state_publisher and ros2_control for a robot simulated in Isaac Sim.

    controllers_file: controllers configuration of the robot without prefix nor namespace.
    namespace: namespace of all the nodes.
    prefix: prefix of the joints and links in robot_description.
    """
    sim_time = {'use_sim_time': True}
    robot_description = adapt_to_hardware_interface(robot_description)
    gripper_joint = _gripper_joint(robot_description)
    with open(controllers_file, encoding='utf-8') as file:
        config = controllers.adapt_controllers(
            yaml.safe_load(file), prefix, namespace, gripper_joint)
    directory, cleanup = _temporary_directory()
    config_path = os.path.join(directory, 'controllers.yaml')
    with open(config_path, 'w', encoding='utf-8') as file:
        yaml.safe_dump(config, file)

    # Given as a parameter to ros2_control too: the Cartesian controllers do not read the topic
    description = {'robot_description': ParameterValue(robot_description, value_type=str)}
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        parameters=[sim_time, description],
        output='screen',
    )
    controller_manager = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=namespace,
        parameters=[config_path, sim_time, description],
        output='screen',
    )

    def spawner(names, *arguments):
        return Node(
            package='controller_manager',
            executable='spawner',
            namespace=namespace,
            arguments=names + ['--controller-manager', 'controller_manager', *arguments],
            output='screen',
        )

    spawners = [
        spawner(controllers.ACTIVE_CONTROLLERS),
        spawner(controllers.INACTIVE_CONTROLLERS, '--inactive'),
        spawner(controllers.INACTIVE_CARTESIAN_CONTROLLERS, '--inactive'),
    ]
    if gripper_joint:
        spawners.append(spawner([controllers.GRIPPER_CONTROLLER]))
    # Connects the interactive marker of RViz to the Cartesian controller
    target_frame_relay = Node(
        package='topic_tools',
        executable='relay',
        namespace=namespace,
        arguments=['motion_control_handle/target_frame', 'cartesian_motion_controller/target_frame'],
        parameters=[sim_time],
        output='screen',
    )
    # Controllers can only be activated when the simulation is running: ros2_control waits for /clock
    wait_for_clock = Node(
        package='link6_isaac_sim', executable='wait_for_clock.py', output='screen')
    return [
        robot_state_publisher,
        controller_manager,
        target_frame_relay,
        wait_for_clock,
        RegisterEventHandler(OnProcessExit(
            target_action=wait_for_clock,
            on_exit=lambda event, _: spawners if event.returncode == 0 else [])),
        cleanup,
    ]


def _gripper_joint(robot_description):
    """Return the name of the actuated joint of the gripper, or '' if there is no gripper."""
    for system in parse_topic_based_systems(robot_description):
        for joint in system.actuated_joints:
            if joint.command_interfaces == ['position']:
                return joint.name
    return ''


def _temporary_directory():
    """Create a temporary directory. Also return the action deleting it on shutdown."""
    directory = tempfile.mkdtemp(prefix='link6_isaac_sim_')
    return directory, RegisterEventHandler(OnShutdown(
        on_shutdown=lambda *_: shutil.rmtree(directory, ignore_errors=True)))
