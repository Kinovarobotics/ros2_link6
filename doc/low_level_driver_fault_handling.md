# Fault handling with the low-level driver

This guide explains how to recover from a fault and return to normal operation with the low-level ROS 2 driver. For a description of the arm states and transitions, see [Link6 arm lifecycle](arm_lifecycle.md).

Start the driver with:

```bash
ros2 launch link6_bringup link6_low_level.launch.py robot_ip:=<ROBOT_IP>
```

These instructions apply only to the low-level driver.

## Monitoring the arm

```bash
ros2 topic echo /kortex3_hardware/feedback
```

The topic is published 10 times per second:

| Field | Meaning |
| :-- | :-- |
| `active_state`, `active_state_name` | Arm state, as described in [Link6 arm lifecycle](arm_lifecycle.md) |
| `operating_mode`, `operating_mode_name` | Operating mode, such as `OPERATING_MODE_HOLD_TO_RUN` or `OPERATING_MODE_MONITORED_STOP` |
| `enabling_device_state` | `true` while the enabling device is pressed |

## Services

All of them use the type `std_srvs/srv/Trigger`.

| Service | Use it when the arm is in | What it does |
| :-- | :-- | :-- |
| `/kortex3_hardware/activate_robot` | `IDLE` | Powers on the arm and waits up to 60 s for `ARM_OPERATIONAL` |
| `/kortex3_hardware/deactivate_robot` | `ARM_OPERATIONAL` | Powers off the arm and waits up to 20 s for `IDLE`. Deactivate the motion controllers first. |
| `/kortex3_hardware/clear_faults` | `IN_FAULT`, `IN_FAULT_POWERED_OFF` | Clears the faults |
| `/kortex3_hardware/exit_recovery_state` | `RECOVERY` | Leaves recovery and waits up to 10 s for `ARM_OPERATIONAL` |

Call one service at a time and wait for its response. While a service is running, the feedback topic stops updating.

## 1. Start the driver

Launch the driver and wait for it to finish starting before you call any service. It connects to the arm, then starts the broadcasters and `joint_trajectory_controller`. `joint_velocity_controller` and `twist_controller` are loaded but inactive.

## 2. Power on the arm

```bash
ros2 service call /kortex3_hardware/activate_robot std_srvs/srv/Trigger
```

If the arm is already operational, the service reports success and does nothing.

In hold-to-run and manual jog modes, the arm moves only while the three-position enabling device is held in its **middle position**.

## 3. When a fault happens

The driver reacts automatically:

- It stops sending motion commands to the arm.
- It deactivates the active controllers that command the robot, including the gripper controller. Broadcasters keep running.
- It does **not** reactivate them after recovery.

Find and remove the cause of the fault before you continue.

## 4. Clear the fault

```bash
ros2 service call /kortex3_hardware/clear_faults std_srvs/srv/Trigger
```

> **Check the state, not only `success`.** The service can report success even if the arm did not reach `ARM_OPERATIONAL`. Read the response `message` or the feedback topic.

> **Gripper:** once the arm leaves the fault state, the gripper may move to the last position it was commanded. Keep clear of it.

Then continue according to the arm state:

| State after clearing | Next step |
| :-- | :-- |
| `ARM_OPERATIONAL` | Go to step 5 |
| `RECOVERY` | Follow the recovery steps below |
| `IDLE` | Power on the arm again (step 2) |
| Still in fault | Resolve the cause, then clear the fault again |

### Recovery steps

1. Press the hand guiding button on the arm.
2. Guide the arm to a safe position.
3. Release the hand guiding button.
4. Call:

```bash
ros2 service call /kortex3_hardware/exit_recovery_state std_srvs/srv/Trigger
```

## 5. Resume normal operation

Once the arm is `ARM_OPERATIONAL`, reactivate the controller you need:

```bash
ros2 control switch_controllers --activate joint_trajectory_controller
```

If you use a gripper, also run:

```bash
ros2 control switch_controllers --activate robotiq_gripper_controller
```

The arm will not follow ROS commands until you do this. To see the controller states, run `ros2 control list_controllers`. The `ros2 control` command comes from the `ros-humble-ros2controlcli` package.
