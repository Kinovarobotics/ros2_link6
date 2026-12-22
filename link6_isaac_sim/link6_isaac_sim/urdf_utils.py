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

"""
URDF helpers. Only the Python standard library is used: this module is imported both by the launch
files (ROS Python) and by the simulation (Isaac Sim Python).
"""

from dataclasses import dataclass, field
import re
import xml.etree.ElementTree as ET

# Isaac Sim publishes all of them for each joint
STATE_INTERFACES = ('position', 'velocity', 'effort')
TOPIC_BASED_PLUGINS = (
    'joint_state_topic_hardware_interface/JointStateTopicSystem',
    # Deprecated name of the same plugin, still used by robotiq_description
    'topic_based_ros2_control/TopicBasedSystem',
)


@dataclass
class ControlledJoint:
    """A joint of a ros2_control system."""

    name: str
    command_interfaces: list
    initial_position: float = 0.0
    mimic: str = ''
    multiplier: float = 1.0


@dataclass
class TopicBasedSystem:
    """A ros2_control system connected to the simulation with topics."""

    name: str
    commands_topic: str
    states_topic: str
    joints: list = field(default_factory=list)

    @property
    def actuated_joints(self):
        """Joints that are commanded directly, i.e. that do not mimic another joint."""
        return [joint for joint in self.joints if not joint.mimic]


def parse_topic_based_systems(urdf):
    """Return the ros2_control systems of a URDF (string) that are connected with topics."""
    robot = ET.fromstring(urdf)
    mimics = _mimic_tags(robot)
    systems = []
    for element in robot.findall('ros2_control'):
        if not _is_topic_based(element):
            continue
        params = {
            p.get('name'): (p.text or '').strip() for p in element.findall('hardware/param')}
        system = TopicBasedSystem(
            name=element.get('name'),
            commands_topic=params['joint_commands_topic'],
            states_topic=params['joint_states_topic'],
        )
        for joint in element.findall('joint'):
            initial = joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
            mimic = mimics.get(joint.get('name'))
            system.joints.append(ControlledJoint(
                name=joint.get('name'),
                command_interfaces=[c.get('name') for c in joint.findall('command_interface')],
                initial_position=float(initial) if initial else 0.0,
                mimic='' if mimic is None else mimic.get('joint'),
                multiplier=1.0 if mimic is None else float(mimic.get('multiplier', '1')),
            ))
        systems.append(system)
    return systems


def _is_topic_based(ros2_control):
    return ros2_control.findtext('hardware/plugin', '').strip() in TOPIC_BASED_PLUGINS


def adapt_to_hardware_interface(urdf):
    """
    Adapt the ros2_control systems of a URDF (string) to joint_state_topic_hardware_interface.

    This is needed by the grippers of robotiq_description:
    - The mimic joints are removed. Otherwise the commands contain their names but no value for
      them, and Isaac Sim ignores such commands. robot_state_publisher computes their positions.
    - All the states published by Isaac Sim are declared. Otherwise the hardware interface stops
      with an error when it receives the effort.
    """
    robot = ET.fromstring(urdf)
    mimics = _mimic_tags(robot)
    for system in filter(_is_topic_based, robot.findall('ros2_control')):
        for joint in system.findall('joint'):
            if joint.get('name') in mimics:
                system.remove(joint)
                continue
            declared = {interface.get('name') for interface in joint.findall('state_interface')}
            for name in STATE_INTERFACES:
                if name not in declared:
                    ET.SubElement(joint, 'state_interface', name=name)
    return ET.tostring(robot, encoding='unicode')


def _mimic_tags(robot):
    return {joint.get('name'): joint.find('mimic') for joint in robot.findall('joint')
            if joint.find('mimic') is not None}


def links_without_inertia(urdf):
    """Return the names of the links of a URDF (string) that have no mass, e.g. frames."""
    return {link.get('name') for link in ET.fromstring(urdf).findall('link')
            if link.find('inertial') is None}


def resolve_package_uris(urdf, get_package_share):
    """
    Replace the package:// URIs with absolute paths.

    Isaac Sim does not know the ROS packages. get_package_share is a function returning the share
    directory of a package.
    """
    return re.sub(r'package://([^/"]+)', lambda match: get_package_share(match.group(1)), urdf)
