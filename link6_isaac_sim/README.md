# link6_isaac_sim

Simulation of the Kinova Link6 in [NVIDIA Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/index.html), controlled with ros2_control. It uses the same controllers configuration as the Gazebo simulation, so the [Controllers & Commands](../README.md#22-controllers--commands) and MoveIt instructions of the main README apply here too, except for the twist controller, which is not loaded.

This package is optional: it builds without Isaac Sim, which is only needed to launch the simulation.

- [1. Setup](#1-setup)
- [2. Usage](#2-usage)
- [3. How it works](#3-how-it-works)
- [4. Using the Link6 in another simulation](#4-using-the-link6-in-another-simulation)
- [5. Tests](#5-tests)
- [6. Troubleshooting](#6-troubleshooting)

## 1. Setup

Tested with Ubuntu 24.04, ROS 2 Jazzy and Isaac Sim 5.1.0.

1. Check that your computer meets the [Isaac Sim requirements](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html).

2. Install the standalone version of Isaac Sim 5.1.0, following the [workstation installation guide](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_workstation.html).

3. Set `ISAACSIM_PATH` to the directory that contains `python.sh`, for example in your `~/.bashrc`:

    ```bash
    export ISAACSIM_PATH=$HOME/isaacsim
    ```

4. Install this repository as described in the [main README](../README.md#112-installation). `rosdep` installs the additional dependencies. To build only what this simulation needs:

    ```bash
    cd $COLCON_WS
    rosdep install --ignore-src --from-paths src -r -y
    colcon build --packages-up-to link6_isaac_sim robotiq_description --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/setup.bash
    ```

## 2. Usage

```bash
ros2 launch link6_isaac_sim link6_isaac_sim.launch.py
```

With a gripper, and without the GUI:

```bash
ros2 launch link6_isaac_sim link6_isaac_sim.launch.py gripper:=robotiq_2f_85 gui:=false
```

The first start can take several minutes, while Isaac Sim fills its caches. The simulation is ready when `Configured and activated joint_trajectory_controller` is displayed. Stop it with Ctrl+C, or by closing Isaac Sim.

| Argument | Default | Description |
| --- | --- | --- |
| `gripper` | none | `robotiq_2f_85` or `robotiq_2f_140` |
| `gui` | `true` | `false` runs the physics only: no window and no rendering |
| `calibration_file` | `link6_description/config/default_calibration.yaml` | Calibration file of your robot |
| `initial_positions_file` | `link6_description/config/initial_positions.yaml` | Initial positions of the joints |
| `isaac_sim_path` | from the environment | Isaac Sim directory. By default, `ISAACSIM_PYTHON_EXE` then `ISAACSIM_PATH` are used |
| `prefix` | none | Prefix of the joints and links, e.g. `left_` |
| `namespace` | none | Namespace of the nodes and topics |

### Moving the robot

`joint_trajectory_controller` is active at startup:

```bash
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory trajectory_msgs/JointTrajectory "{
  joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6],
  points: [{positions: [0.5, -0.4, 1.2, 0.3, -0.5, 0.4], time_from_start: {sec: 4}}]}"
```

The other controllers are loaded but inactive:

| Controller | At startup |
| --- | --- |
| `joint_state_broadcaster` | active |
| `joint_trajectory_controller` | active |
| `robotiq_gripper_controller` (with a gripper) | active |
| `joint_velocity_controller` | inactive |
| `cartesian_motion_controller`, `motion_control_handle` | inactive |

For example, to use the Cartesian controller:

```bash
ros2 control switch_controllers --activate cartesian_motion_controller --deactivate joint_trajectory_controller
```

The gripper starts closed. To open it:

```bash
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.0, max_effort: 100.0}}"
```

### RViz and MoveIt

The simulation publishes `/clock`: start the other nodes with `use_sim_time`.

```bash
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix link6_control)/share/link6_control/config/link6_config.rviz --ros-args -p use_sim_time:=true
```

```bash
ros2 launch link6_moveit_config move_group.launch.py use_sim_time:=true use_rviz:=true
```

## 3. How it works

```
controllers <-> ros2_control <-> JointStateTopicSystem <-- /isaac_joint_states ----- Isaac Sim
                                                       --- /isaac_joint_commands -->
```

- The robot is imported from `link6_description` each time the simulation starts. There is no USD file to keep up to date with the URDF.
- `sim_isaac:=true` in `link6.urdf.xacro` selects the [joint_state_topic_hardware_interface](https://github.com/ros-controls/topic_based_hardware_interfaces) hardware interface. The topics, the command interfaces and the initial positions used in Isaac Sim are read from the `<ros2_control>` tags of the URDF.
- With a gripper, only its actuated joint is known by ros2_control and present in `/joint_states`. `robot_state_publisher` computes the position of its mimic joints.
- The arm is controlled in velocity, like the real robot. Gravity is disabled on the robot, because the real one compensates it; objects added to the scene are subject to gravity.
- The physics runs at 120 Hz, and each step publishes the joint states then `/clock`, which paces ros2_control. If the computer is too slow, the simulated time slows down.

| Topic | Type | Description |
| --- | --- | --- |
| `/isaac_joint_commands` | `sensor_msgs/JointState` | Velocity commands of the arm |
| `/isaac_gripper_commands` | `sensor_msgs/JointState` | Position command of the gripper |
| `/isaac_joint_states` | `sensor_msgs/JointState` | State of all the joints |
| `/clock` | `rosgraph_msgs/Clock` | Simulated time |

These are internal: use `/joint_states` and the controllers instead.

**Limitations:** the simulation has no force/torque sensor and none of the services of the real robot (operating modes, faults, programs, protection zones). The dynamics have not been identified on a real Link6: do not rely on them for forces or cycle times.

## 4. Using the Link6 in another simulation

- `link6_isaac_sim.isaac_robot.add_robot(stage, urdf_path, usd_directory, prim_path)` adds the robot described by a URDF, with its ROS interface, to the stage of your own Isaac Sim application. Call it before the physics is initialized. The `/clock` publisher is included. [simulation.py](link6_isaac_sim/simulation.py) is an example.
- `link6_isaac_sim.launch_utils` has the matching launch actions: `isaac_sim_actions` (Isaac Sim) and `arm_control_actions` (robot_state_publisher, ros2_control and the controllers). [link6_isaac_sim.launch.py](launch/link6_isaac_sim.launch.py) is an example.

Isaac Sim has its own Python 3.11, which cannot import the Python packages of ROS 2 Jazzy. Code running in it can only import this package, not `rclpy` from `/opt/ros`.

## 5. Tests

They do not need Isaac Sim:

```bash
colcon test --packages-select link6_isaac_sim && colcon test-result --verbose
```

## 6. Troubleshooting

- **`Isaac Sim not found`**: set `ISAACSIM_PATH` (see [Setup](#1-setup)), or use the `isaac_sim_path` argument.
- **`Loader for controller 'robotiq_gripper_controller' ... not found`**: `sudo apt install ros-jazzy-gripper-controllers`.
- **`Moved backwards in time`, or jerky motion**: another simulation is publishing `/clock`. Stop it, or use another `ROS_DOMAIN_ID`.
