# Link6 arm lifecycle

This guide describes the main states of the Link6 arm and how it moves between them. For the commands to use with the low-level ROS 2 driver, see [Fault handling with the low-level driver](low_level_driver_fault_handling.md).

## State diagram

```mermaid
stateDiagram-v2
    state "IDLE (powered off)" as IDLE
    state "ARM_OPERATIONAL" as OPERATIONAL
    state "IN_FAULT" as FAULT
    state "IN_FAULT_POWERED_OFF" as FAULT_OFF
    state "RECOVERY (hand guiding needed)" as RECOVERY

    [*] --> IDLE : arm boots
    IDLE --> OPERATIONAL : power on
    OPERATIONAL --> IDLE : power off
    OPERATIONAL --> FAULT : fault
    OPERATIONAL --> FAULT_OFF : fault with power off
    FAULT --> OPERATIONAL : clear faults
    FAULT --> RECOVERY : clear faults
    FAULT_OFF --> IDLE : clear faults
    RECOVERY --> OPERATIONAL : hand guide, then exit recovery
```

The diagram shows the usual paths, not every state the arm can report.

## States

| State | Meaning |
| :-- | :-- |
| `IDLE` | The arm has booted and is not powered on |
| `ARM_OPERATIONAL` | The arm is powered on and can accept motion commands |
| `IN_FAULT` | A fault occurred and must be cleared |
| `IN_FAULT_POWERED_OFF` | A fault occurred and the arm is powered off |
| `RECOVERY` | The faults are cleared, but the arm must be hand guided to a safe position |

## State transitions

| From | To | What causes it |
| :-- | :-- | :-- |
| `IDLE` | `ARM_OPERATIONAL` | Powering on the arm |
| `ARM_OPERATIONAL` | `IDLE` | Powering off the arm |
| `ARM_OPERATIONAL` | `IN_FAULT` | A fault, such as an emergency stop or a self-collision |
| `ARM_OPERATIONAL` | `IN_FAULT_POWERED_OFF` | A fault that also powers off the arm |
| `IN_FAULT` | `ARM_OPERATIONAL` | Clearing the faults, when no recovery is needed |
| `IN_FAULT` | `RECOVERY` | Clearing the faults, when recovery is needed |
| `IN_FAULT_POWERED_OFF` | `IDLE` | Clearing the faults. The arm must then be powered on again. |
| `RECOVERY` | `ARM_OPERATIONAL` | Hand guiding the arm to a safe position, then exiting recovery |

## Operating modes

The operating mode is separate from the arm state. Being in `ARM_OPERATIONAL` does not guarantee that the arm will move. For example, it does not move in monitored stop, and in hold-to-run or manual jog mode it moves only while the enabling device is held in its middle position.
