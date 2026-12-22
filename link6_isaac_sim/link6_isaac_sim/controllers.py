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

"""Configuration of the controllers, derived from the one of the Gazebo simulation."""

import copy

# Active controllers, and controllers that are loaded but inactive (see "Listing & Switching
# Controllers" in the README of the repository)
ACTIVE_CONTROLLERS = ['joint_state_broadcaster', 'joint_trajectory_controller']
INACTIVE_CONTROLLERS = ['joint_velocity_controller']
# Same, but in packages that are built from source: kept apart so that the others work without them
INACTIVE_CARTESIAN_CONTROLLERS = ['cartesian_motion_controller', 'motion_control_handle']
GRIPPER_CONTROLLER = 'robotiq_gripper_controller'

# Controller parameters containing names of joints or links
_NAME_PARAMETERS = ('joint', 'joints', 'robot_base_link', 'end_effector_link')


def adapt_controllers(config, prefix='', namespace='', gripper_joint=''):
    """
    Adapt a controllers configuration to a robot with a prefix and / or in a namespace.

    config: content of a controllers YAML file for the robot without prefix nor namespace.
    gripper_joint: name of the actuated joint of the gripper, with its prefix.
    """
    adapted = {}
    for node, content in copy.deepcopy(config).items():
        parameters = content['ros__parameters']
        if node != 'controller_manager':
            for name in _NAME_PARAMETERS:
                value = parameters.get(name)
                if isinstance(value, list):
                    parameters[name] = [prefix + item for item in value]
                elif value is not None:
                    parameters[name] = prefix + value
            for section in ('constraints', 'gains'):
                parameters.update(_prefix_joint_keys(parameters, section, prefix))
        if node == GRIPPER_CONTROLLER and gripper_joint:
            parameters['joint'] = gripper_joint
        namespace = namespace.strip('/')
        adapted[f'/{namespace}/{node}' if namespace else node] = content
    return adapted


def _prefix_joint_keys(parameters, section, prefix):
    """Prefix the joint names used as keys, e.g. in the gains of joint_trajectory_controller."""
    if section not in parameters:
        return {}
    joints = [name[len(prefix):] for name in parameters.get('joints', [])]
    return {section: {
        prefix + key if key in joints else key: value
        for key, value in parameters[section].items()
    }}
