# onrobot_rg6_hardware

> **ROS 2 `ros2_control` hardware interface for the OnRobot RG6 gripper**

<img width="800" height="450" alt="PXL_20260617_0951003192-ezgif com-optimize" src="https://github.com/user-attachments/assets/818205c4-dcdc-4468-aeef-a386318cd8cf" />

Communicates with the RG6 gripper over **Modbus/TCP** through the OnRobot Compute Box, exposing the gripper as a standard `ros2_control` `SystemInterface` plugin. Compatible with `GripperActionController`, MoveIt 2, and any other `ros2_control`-based pipeline.

| | |
|---|---|
| **ROS distro** | ROS 2 Humble |
| **Protocol** | Modbus/TCP — port `502`, slave id `65` |
| **Default IP** | `192.168.1.1` (OnRobot Compute Box) |
| **Joint model** | Single prismatic `gripper_width_joint` — inner finger gap in metres (`total_width - finger_width`) |
| **Joint range** | `0.002 m` (closed) → `0.152 m` (open) with default `finger_width=0.008` |
| **Hardware range** | `0.010 m` (min) → `0.160 m` (max) total opening |
| **Force range** | 25 N – 120 N (set via parameter) |

---

## Table of Contents

- [Prerequisites](#prerequisites)
- [Build](#build)
- [Launch](#launch)
- [Gripper Commands](#gripper-commands)
- [Architecture](#architecture)
- [Configuration Reference](#configuration-reference)
- [Register Map](#register-map)
- [URDF Integration](#urdf-integration)
- [Integrating into a Larger URDF](#integrating-into-a-larger-urdf)
- [Known Limitations](#known-limitations)

---

## Prerequisites

### System dependency

```bash
sudo apt install libmodbus-dev
```

### ROS 2 dependencies

```bash
sudo apt install \
  ros-humble-hardware-interface \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-gripper-controllers \
  ros-humble-joint-state-broadcaster \
  ros-humble-xacro \
  ros-humble-robot-state-publisher
```

Or resolve everything at once with `rosdep` from the workspace root:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

---

## Build

```bash
# From the workspace root (the directory containing src/)
source /opt/ros/humble/setup.bash
colcon build --packages-select onrobot_rg6_hardware --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## Launch

```bash
ros2 launch onrobot_rg6_hardware rg6_control.launch.py
```

All launch arguments are optional — defaults target `192.168.1.1`:

```bash
ros2 launch onrobot_rg6_hardware rg6_control.launch.py \
  ip:=192.168.1.1 \
  port:=502 \
  slave_id:=65 \
  target_force:=40
```

On a successful start you should see:

```
[ros2_control_node] Connected to OnRobot at 192.168.1.1:502 (slave 65)
[ros2_control_node] Configured. Initial width = 0.0720 m
[ros2_control_node] Activated
```

And `ros2 control list_controllers` should show both controllers **active**:

```
gripper_controller[position_controllers/GripperActionController] active
joint_state_broadcaster[joint_state_broadcaster/JointStateBroadcaster] active
```

---

## Gripper Commands

All positions are **inner finger gap in metres** (`total_opening_width - finger_width`). With the default `finger_width=0.008 m`:

| State | Position (m) | Total hardware width (m) |
|---|---|---|
| Fully closed | `0.002` | `0.010` |
| Fully open | `0.152` | `0.160` |

> **Note:** If you change the `finger_width` parameter, subtract that value from the hardware width to get the joint position. E.g. with `finger_width=0.010`, fully open = `0.160 - 0.010 = 0.150 m`.

### Via action (recommended)

```bash
# Open gripper
ros2 action send_goal /gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.152, max_effort: 40.0}}"

# Close gripper
ros2 action send_goal /gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.002, max_effort: 40.0}}"

# Move to ~80 mm total opening (72 mm inner gap with default finger_width)
ros2 action send_goal /gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.072, max_effort: 40.0}}"
```

> **Note:** `max_effort` is passed through `GripperActionController` but the current
> hardware implementation uses the `target_force` launch/URDF parameter for the actual
> Modbus force register. Wiring `max_effort` to the hardware at runtime is a planned
> extension (see [Known Limitations](#known-limitations)).

### Monitor joint state

```bash
ros2 topic echo /joint_states
```

---

## Architecture

```
rg6_control.launch.py
  ├── robot_state_publisher          publishes /tf from URDF
  ├── ros2_control_node              controller_manager (50 Hz)
  │     └── Rg6SystemInterface      pluginlib SystemInterface plugin
  │           └── ModbusClient      RAII libmodbus wrapper, 500 ms timeout
  ├── joint_state_broadcaster   ──►  /joint_states
  └── gripper_controller        ◄──  /gripper_controller/gripper_cmd  (GripperCommand action)
```

### Lifecycle

| Transition | What happens |
|---|---|
| `on_init` | Parse URDF `hardware_parameters`; validate joint config |
| `on_configure` | Open Modbus TCP connection; seed state from actual hardware width |
| `on_activate` | Begin `read`/`write` loop |
| `on_deactivate` | Send stop command to gripper |
| `on_cleanup` | Close Modbus connection |

### Read / Write loop

- **`read()`** — FC3 read of 10 holding registers from `0x0102`; extracts actual width (subtracts `finger_width` to produce the joint position) and status word (busy / grip-detected). Derives `velocity` state from successive position reads divided by `period`. Returns `ERROR` on comms failure.
- **`write()`** — FC16 write of target force, target width (`hw_position_command_ + finger_width`), and grip control word to `0x0000`. Suppresses redundant writes when the command has not changed.

---

## Configuration Reference

### Launch arguments

| Argument | Default | Description |
|---|---|---|
| `ip` | `192.168.1.1` | IP address of the OnRobot Compute Box |
| `port` | `502` | Modbus TCP port |
| `slave_id` | `65` | Modbus slave / unit ID |
| `target_force` | `40` | Grip force in Newtons (range: 25–120) |

### URDF `hardware_parameters`

The same values can be set directly in the URDF `<ros2_control>` block. The `finger_width` parameter (metres) is subtracted from the raw hardware width before reporting the joint state, and added back to the command before writing to the Modbus register:

```xml
<hardware>
  <plugin>onrobot_rg6_hardware/Rg6SystemInterface</plugin>
  <param name="ip">192.168.1.1</param>
  <param name="port">502</param>
  <param name="slave_id">65</param>
  <param name="target_force">40</param>
  <param name="finger_width">0.008</param>
</hardware>
```

### Controller tuning (`config/rg6_controllers.yaml`)

| Parameter | Default | Description |
|---|---|---|
| `update_rate` | `50` Hz | Controller manager loop rate |
| `goal_tolerance` | `0.002` m | Position tolerance for action success (2 mm) |
| `stall_velocity_threshold` | `0.001` m/s | Below this speed the gripper is considered stalled |
| `stall_timeout` | `1.0` s | Time before a stalled gripper is reported as done |

---

## Register Map

All register addresses and scaling constants live in a single header:
`include/onrobot_rg6_hardware/rg6_registers.hpp`

### Write (FC16 — robot → gripper)

| Address | Register | Units | Description |
|---|---|---|---|
| `0x0000` | Target force | 0.1 N | Grip force (250–1200 → 25–120 N) |
| `0x0001` | Target width | 0.1 mm | Target opening (0–1600 → 0–160 mm) — hardware total width |
| `0x0002` | Control word | — | `bit0` = grip/move, `bit3` = stop |

### Read (FC3 — gripper → robot)

Base address `0x0102`, block of 10 registers:

| Offset | Field | Units | Description |
|---|---|---|---|
| `+0` | Status word | — | `bit0` = busy, `bit1` = grip detected |
| `+9` | Actual width | 0.1 mm | Current measured total opening |

> **⚠️ Verify before first use:** The read-block base (`0x0102`) and the actual-width
> offset (`+9`) are derived from the community `roboticsgroup/onrobot` reference
> implementation (`STATUS_RG=258`, `ACTUAL_WIDTH_RG=267`). Cross-check these against
> the official **OnRobot RG2/RG6 Modbus Register Specification** and adjust
> `STATUS_READ_BASE` and `WIDTH_IDX` in `rg6_registers.hpp` if they differ. The
> write-side map is well-established and does not need verification.

---

## URDF Integration

### Standalone (testing / single-gripper)

The included `rg6_standalone.urdf.xacro` attaches the gripper to a fixed world frame
and is used automatically by the launch file.

### Integrating into a Larger URDF

Use the reusable macro from `description/urdf/rg6_macro.xacro`:

```xml
<xacro:include filename="$(find onrobot_rg6_hardware)/description/urdf/rg6_macro.xacro"/>

<!-- Instantiate with an optional prefix for multi-robot setups -->
<xacro:onrobot_rg6
  prefix="gripper_"
  ip="192.168.1.1"
  port="502"
  slave_id="65"
  target_force="60"
  finger_width="0.008"/>
```

Then attach the gripper base to your robot's tool flange with a fixed joint:

```xml
<joint name="flange_to_gripper" type="fixed">
  <parent link="tool0"/>
  <child  link="gripper_rg6_base_link"/>
  <origin xyz="0 0 0" rpy="0 0 0"/>
</joint>
```

The macro exposes a single `<prefix>gripper_width_joint` with:
- `position` command interface (inner finger gap in metres: `total_width - finger_width`)
- `position` state interface (current inner finger gap in metres)
- `velocity` state interface (derived from successive position reads)

The URDF also includes a full 4-bar linkage kinematic model: `finger_joint` mimics
`gripper_width_joint` so that inner/outer knuckle and inner finger links animate
correctly for visualisation and MoveIt planning. No additional mimic joints are required.

---

## Known Limitations

| # | Limitation | Workaround / Planned fix |
|---|---|---|
| 1 | `max_effort` from `GripperCommand` action is not forwarded to the Modbus force register at runtime | Set `target_force` as a launch/URDF parameter; GPIO command interface planned |
| 2 | Read-block register offsets need verification against the official OnRobot Modbus spec | See [Register Map](#register-map) warning above |
| 3 | Only one active Modbus TCP connection at a time (Compute Box limitation) | Ensure no other Modbus client is connected when running this interface |
