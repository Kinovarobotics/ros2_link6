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

"""These tests do not need Isaac Sim."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

from link6_isaac_sim import controllers, launch_utils, urdf_utils


def link6_urdf(**arguments):
    path = os.path.join(
        get_package_share_directory('link6_description'), 'urdf', 'link6.urdf.xacro')
    return xacro.process_file(path, mappings={'sim_isaac': 'true', **arguments}).toxml()


def skip_without_gripper_description(gripper):
    if gripper:
        try:
            get_package_share_directory('robotiq_description')
        except LookupError:
            pytest.skip('robotiq_description is not installed')


def test_arm_system():
    system, = urdf_utils.parse_topic_based_systems(link6_urdf(prefix='left_'))
    assert system.commands_topic == '/isaac_joint_commands'
    assert system.states_topic == '/isaac_joint_states'
    assert [joint.name for joint in system.joints] == [f'left_joint_{i}' for i in range(1, 7)]
    assert all(joint.command_interfaces == ['velocity'] for joint in system.joints)
    assert system.joints[2].initial_position == pytest.approx(1.57)


def test_other_hardware_is_ignored():
    urdf = link6_urdf(sim_isaac='false')
    assert urdf_utils.parse_topic_based_systems(urdf) == []


@pytest.mark.parametrize('gripper, joint', [
    ('robotiq_2f_85', 'robotiq_85_left_knuckle_joint'),
    ('robotiq_2f_140', 'finger_joint'),
])
def test_gripper_system(gripper, joint):
    skip_without_gripper_description(gripper)
    urdf = link6_urdf(gripper=gripper)
    _, system = urdf_utils.parse_topic_based_systems(urdf)
    assert system.commands_topic == '/isaac_gripper_commands'
    assert [j.name for j in system.actuated_joints] == [joint]
    assert len(system.joints) == 6
    assert {j.multiplier for j in system.joints if j.mimic == joint} == {-1.0, 1.0}
    assert launch_utils._gripper_joint(urdf) == joint


@pytest.mark.parametrize('gripper', ['', 'robotiq_2f_85', 'robotiq_2f_140'])
def test_adapt_to_hardware_interface(gripper):
    skip_without_gripper_description(gripper)
    urdf = link6_urdf(gripper=gripper)
    adapted = urdf_utils.adapt_to_hardware_interface(urdf)
    for joint in ET.fromstring(adapted).findall('ros2_control/joint'):
        names = [interface.get('name') for interface in joint.findall('state_interface')]
        assert sorted(names) == ['effort', 'position', 'velocity']
    systems = urdf_utils.parse_topic_based_systems(urdf)
    adapted_systems = urdf_utils.parse_topic_based_systems(adapted)
    assert [s.joints for s in adapted_systems] == [s.actuated_joints for s in systems]
    # Other hardware is not modified
    other = link6_urdf(sim_isaac='false')
    unchanged = ET.tostring(ET.fromstring(other), encoding='unicode')
    assert urdf_utils.adapt_to_hardware_interface(other) == unchanged


def test_links_without_inertia():
    assert urdf_utils.links_without_inertia(link6_urdf()) == {
        'world', 'end_effector_link', 'tool_frame'}


def test_resolve_package_uris():
    resolved = urdf_utils.resolve_package_uris(
        '<mesh filename="package://my_package/meshes/a.stl"/>', lambda name: f'/share/{name}')
    assert ET.fromstring(resolved).get('filename') == '/share/my_package/meshes/a.stl'


def test_adapt_controllers():
    path = os.path.join(
        get_package_share_directory('link6_control'), 'config', 'kortex3_sim_controllers.yaml')
    with open(path, encoding='utf-8') as file:
        config = yaml.safe_load(file)
    assert controllers.adapt_controllers(config) == config

    adapted = controllers.adapt_controllers(config, 'left_', '/arm/', 'left_finger_joint')
    assert set(adapted) == {f'/arm/{name}' for name in config}
    trajectory = adapted['/arm/joint_trajectory_controller']['ros__parameters']
    assert trajectory['joints'] == [f'left_joint_{i}' for i in range(1, 7)]
    assert set(trajectory['gains']) == set(trajectory['joints'])
    assert trajectory['constraints']['left_joint_1'] == {'goal': 0.001}
    assert trajectory['constraints']['goal_time'] == 0.0
    cartesian = adapted['/arm/cartesian_motion_controller']['ros__parameters']
    assert cartesian['robot_base_link'] == 'left_base_link'
    gripper = adapted['/arm/robotiq_gripper_controller']['ros__parameters']
    assert gripper['joint'] == 'left_finger_joint'


def test_isaac_sim_not_found(monkeypatch, tmp_path):
    monkeypatch.delenv('ISAACSIM_PATH', raising=False)
    monkeypatch.delenv('ISAACSIM_PYTHON_EXE', raising=False)
    with pytest.raises(RuntimeError, match='Isaac Sim not found'):
        launch_utils.find_isaac_sim_python()
    with pytest.raises(RuntimeError, match='does not exist'):
        launch_utils.find_isaac_sim_python(str(tmp_path))


def test_isaac_sim_found(monkeypatch, tmp_path):
    python = tmp_path / 'python.sh'
    python.touch(mode=0o755)
    monkeypatch.delenv('ISAACSIM_PYTHON_EXE', raising=False)
    monkeypatch.setenv('ISAACSIM_PATH', str(tmp_path))
    assert launch_utils.find_isaac_sim_python() == str(python)
