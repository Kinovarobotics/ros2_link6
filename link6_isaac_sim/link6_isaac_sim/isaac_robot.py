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
Add robots controlled with ros2_control to an Isaac Sim stage.

This module runs in the Python interpreter of Isaac Sim, after the SimulationApp has been created
and the isaacsim.ros2.bridge and isaacsim.asset.importer.urdf extensions have been enabled.
"""

import math
import os

import omni.graph.core as og
import omni.kit.commands
from pxr import Gf, PhysxSchema, Usd, UsdPhysics
import usdrt.Sdf

from link6_isaac_sim.urdf_utils import links_without_inertia, parse_topic_based_systems

# Gains of the joint drives, in N.m/rad and N.m.s/rad. The torque remains limited by the effort
# limits of the URDF.
VELOCITY_DRIVE_DAMPING = 1.0e4
POSITION_DRIVE_STIFFNESS = 100.0
POSITION_DRIVE_DAMPING = 5.0

FRAME_MASS = 1.0e-3  # kg
FRAME_INERTIA = 1.0e-6  # kg.m^2


def add_robot(stage, urdf_path, usd_directory, prim_path='/World/link6'):
    """
    Add the robot described by a URDF file to the stage and connect it to ROS.

    Everything is configured from the ros2_control systems of the URDF that use
    joint_state_topic_hardware_interface: topics, command interfaces and initial positions of the
    joints.
    usd_directory: where to write the converted robot. Must exist while the simulation runs.
    """
    with open(urdf_path, encoding='utf-8') as file:
        urdf = file.read()
    systems = parse_topic_based_systems(urdf)
    if not systems:
        raise ValueError(
            f'No ros2_control system using joint_state_topic_hardware_interface in {urdf_path}')

    robot = stage.DefinePrim(prim_path, 'Xform')
    robot.GetReferences().AddReference(_convert_urdf(urdf_path, usd_directory))

    joints = {
        prim.GetName(): prim for prim in Usd.PrimRange(robot) if prim.IsA(UsdPhysics.RevoluteJoint)
    }
    for system in systems:
        for joint in system.actuated_joints:
            _configure_joint(joints[joint.name], joint)
    _configure_mimic_joints(systems, joints)
    _set_frame_masses(robot, links_without_inertia(urdf))
    _disable_gravity(robot)

    articulation = next(
        prim for prim in Usd.PrimRange(robot) if prim.HasAPI(UsdPhysics.ArticulationRootAPI))
    _create_ros_graph(f'{prim_path}_ros_graph', str(articulation.GetPath()), systems)
    return robot


def _convert_urdf(urdf_path, usd_directory):
    """Convert the URDF to USD and return the path of the USD file."""
    _, config = omni.kit.commands.execute('URDFCreateImportConfig')
    config.set_merge_fixed_joints(False)  # keep all the frames of the URDF
    config.set_fix_base(True)
    config.set_self_collision(False)
    config.set_import_inertia_tensor(True)
    config.set_parse_mimic(True)
    config.set_make_default_prim(True)
    config.set_create_physics_scene(False)
    config.set_distance_scale(1.0)
    usd_path = os.path.join(usd_directory, 'robot.usd')
    success, _ = omni.kit.commands.execute(
        'URDFParseAndImportFile', urdf_path=urdf_path, import_config=config, dest_path=usd_path)
    if not success:
        raise RuntimeError(f'Isaac Sim could not import {urdf_path}')
    return usd_path


def _configure_joint(prim, joint):
    """Set the initial position of a joint, and its drive according to its command interface."""
    _set_joint_position(prim, joint.initial_position)
    if 'velocity' in joint.command_interfaces:
        stiffness, damping = 0.0, VELOCITY_DRIVE_DAMPING
    else:
        stiffness, damping = POSITION_DRIVE_STIFFNESS, POSITION_DRIVE_DAMPING
    # USD angular units are degrees
    drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
    drive.CreateTypeAttr('force')
    drive.CreateStiffnessAttr(math.radians(stiffness))
    drive.CreateDampingAttr(math.radians(damping))
    drive.CreateTargetPositionAttr(math.degrees(joint.initial_position))
    drive.CreateTargetVelocityAttr(0.0)


def _set_joint_position(prim, position):
    state = PhysxSchema.JointStateAPI.Apply(prim, 'angular')
    state.CreatePositionAttr(math.degrees(position))
    state.CreateVelocityAttr(0.0)


def _configure_mimic_joints(systems, joints):
    """Start the mimic joints at positions that are consistent with the joint they follow."""
    positions = {j.name: j.initial_position for s in systems for j in s.actuated_joints}
    for system in systems:
        for joint in system.joints:
            if not joint.mimic:
                continue
            prim = joints[joint.name]
            _set_joint_position(prim, joint.multiplier * positions[joint.mimic])
            # PhysX requires limits on mimic joints, but some are continuous in the URDF
            revolute = UsdPhysics.RevoluteJoint(prim)
            for limit, default in (
                    (revolute.GetLowerLimitAttr(), -180.0), (revolute.GetUpperLimitAttr(), 180.0)):
                if not math.isfinite(limit.Get()):
                    limit.Set(default)
            # The importer omits the reference of the joints that come before the one they follow
            for schema in prim.GetAppliedSchemas():
                if schema.startswith('PhysxMimicJointAPI:'):
                    mimic = PhysxSchema.PhysxMimicJointAPI(prim, schema.split(':')[1])
                    mimic.GetReferenceJointRel().SetTargets([joints[joint.mimic].GetPath()])


def _set_frame_masses(robot, names):
    """Give a negligible mass to the links that are only frames: by default, PhysX uses 1 kg."""
    for prim in Usd.PrimRange(robot):
        if prim.GetName() in names and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            mass = UsdPhysics.MassAPI.Apply(prim)
            mass.CreateMassAttr(FRAME_MASS)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(FRAME_INERTIA))


def _disable_gravity(robot):
    """
    Disable gravity on the links of the robot (not on the objects it interacts with).

    The controller of the real arm compensates gravity.
    """
    for prim in Usd.PrimRange(robot):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)


def _create_ros_graph(graph_path, articulation_path, systems):
    """
    Create the graph connecting the robot to ros2_control, evaluated at every physics step.

    /clock is published after the joint states because it triggers the ros2_control loop, which
    then reads the joint states of the current step.
    """
    keys = og.Controller.Keys
    nodes = [
        ('PhysicsStep', 'isaacsim.core.nodes.OnPhysicsStep'),
        ('Context', 'isaacsim.ros2.bridge.ROS2Context'),
        ('SimulationTime', 'isaacsim.core.nodes.IsaacReadSimulationTime'),
    ]
    connections = []
    values = [('SimulationTime.inputs:resetOnStop', False)]
    previous = 'PhysicsStep.outputs:step'

    for i, system in enumerate(systems):
        subscriber, controller = f'SubscribeCommands{i}', f'ArticulationController{i}'
        nodes += [
            (subscriber, 'isaacsim.ros2.bridge.ROS2SubscribeJointState'),
            (controller, 'isaacsim.core.nodes.IsaacArticulationController'),
        ]
        connections += [
            ('PhysicsStep.outputs:step', f'{subscriber}.inputs:execIn'),
            ('Context.outputs:context', f'{subscriber}.inputs:context'),
            (f'{subscriber}.outputs:execOut', f'{controller}.inputs:execIn'),
            (f'{subscriber}.outputs:jointNames', f'{controller}.inputs:jointNames'),
            (f'{subscriber}.outputs:positionCommand', f'{controller}.inputs:positionCommand'),
            (f'{subscriber}.outputs:velocityCommand', f'{controller}.inputs:velocityCommand'),
        ]
        values += [
            (f'{subscriber}.inputs:topicName', system.commands_topic),
            (f'{subscriber}.inputs:queueSize', 1),  # only the latest command is relevant
            (f'{controller}.inputs:robotPath', articulation_path),
        ]

    for i, topic in enumerate(sorted({system.states_topic for system in systems})):
        publisher = f'PublishStates{i}'
        nodes.append((publisher, 'isaacsim.ros2.bridge.ROS2PublishJointState'))
        connections += [
            (previous, f'{publisher}.inputs:execIn'),
            ('Context.outputs:context', f'{publisher}.inputs:context'),
            ('SimulationTime.outputs:simulationTime', f'{publisher}.inputs:timeStamp'),
        ]
        values += [
            (f'{publisher}.inputs:topicName', topic),
            (f'{publisher}.inputs:targetPrim', [usdrt.Sdf.Path(articulation_path)]),
        ]

    nodes.append(('PublishClock', 'isaacsim.ros2.bridge.ROS2PublishClock'))
    connections += [
        (previous, 'PublishClock.inputs:execIn'),
        ('Context.outputs:context', 'PublishClock.inputs:context'),
        ('SimulationTime.outputs:simulationTime', 'PublishClock.inputs:timeStamp'),
    ]
    og.Controller.edit(
        {
            'graph_path': graph_path,
            'evaluator_name': 'execution',
            'pipeline_stage': og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
        },
        {keys.CREATE_NODES: nodes, keys.CONNECT: connections, keys.SET_VALUES: values},
    )
