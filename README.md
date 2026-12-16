# OpenArmX Leader-Follower Teleoperation Package (`openarmx_teleop_bimanual`)

English | [简体中文](README_CN.md)

**Version**: `V6.1`

This package implements **bimanual / single-arm leader-follower teleoperation** for **OpenArmX V6.1** (ORIBOT motors + modular / 4-in-1 unified controller architecture), providing two operating modes:

1. **No Gravity Compensation Mode (`teleop_bimanual.launch.py`)**: The leader-side motors remain completely disabled (zero-resistance free backdriving), supporting real-time bimanual or single-arm control of the follower side.
2. **Gravity Compensation Mode (`teleop_bimanual_with_gravitycomp.launch.py`)**: The leader-side motors are enabled and compute real-time gravity compensation, damping, and stationary hold torques based on the OpenArmX URDF, providing a lightweight, "weightless" backdriving experience.

---

## Integration with OpenArmX V6.1 Architecture

- **Motor SDK**: Uses `openarmx::oribot_motor` from the new `openarmx_can` package (`OB04 / OB03 / OB00`, ID `1~7` joints + `8` gripper), with parameterized `can_fd` configuration.
- **Decoupled Follower Protocol (Compatible with 4-in-1 `unified` Controller Mode)**:
  - **7-DOF Arm** (two protocols switchable via `arm_command_mode`):
    - `joint_reference` (**Default & Recommended**): Publishes `openarmx_interfaces/msg/JointReference7` to `/{side}_forward_position_controller/joint_reference`, synchronously sending joint positions `q`, velocity feedforward `dq`, timestamps, and sequence numbers, with automatic protection based on URDF joint limits and maximum velocities to fully leverage the smoothness of the follower-side RNEA dynamics feedforward.
    - `commands` (Lightweight Compatibility Mode): Publishes a **7-dimensional** `std_msgs/msg/Float64MultiArray` to `/{side}_forward_position_controller/commands`.
  - **1-DOF Independent Gripper** (when `has_gripper:=true`):
    - Publishes a **1-dimensional** `std_msgs/msg/Float64MultiArray` to `/{side}_gripper_forward_position_controller/commands` (`0.0 ~ 0.044 m`; if using the legacy `openarmx.control_v2.launch.py` entry point, set `follower_gripper_controller_suffix:=gripper_controller`).
  - **Automatic Integration with 4-in-1 Mux**: When the follower runs in `execution:=unified` (4-in-1) mode, output on either arm topic automatically triggers `openarmx_controller_mux` to switch to the real-time joint control channel without manual controller switching.
- **Soft-Start Transition (Jump Prevention)**: Enabled by default (`soft_start_enable:=true`). At startup, it automatically reads the follower's current pose from `/joint_states`; if there is a posture discrepancy between leader and follower, it smoothly transitions to the leader pose along an S-curve within `soft_start_duration_s` (default `1.5s`), preventing sudden jerks on startup.
- **Automatic Gravity Compensation Model**: Automatically renders the new `openarmx_integrated_description/urdf/robot/openarmx.urdf.xacro` via `xacro` by default (**manually generating `/tmp/v10_bimanual.urdf` is no longer required**). When `has_gripper:=true`, the KDL kinematics/dynamics chain tip automatically points to `openarmx_{left,right}_hand`, fully accounting for the gravity torque of Motor 8 and the gripper separated in the new modular URDF.

---

## System Topology (4-Arm Single-Host Example)

> **Note**: The leader side and follower side must use **different CAN interfaces**. Never configure both the leader arm and follower arm on the same CAN port.

```text
Leader (this package, direct CAN)                Follower (ros2_control + 4-in-1 Mux)
┌─────────────────────────────────┐              ┌──────────────────────────────────────────────────┐
│ Right Arm (can0) 7-DOF + Gripper│ ─JointRef7──→ /right_forward_position_controller/joint_reference
│                                 │ ─Float64(1D)→ /right_gripper_forward_position_controller/commands
├─────────────────────────────────┤              ├──────────────────────────────────────────────────┤
│ Left Arm  (can1) 7-DOF + Gripper│ ─JointRef7──→ /left_forward_position_controller/joint_reference
│                                 │ ─Float64(1D)→ /left_gripper_forward_position_controller/commands
└─────────────────────────────────┘              └──────────────────────────────────────────────────┘
```

---

## 1. Build

```bash
cd ~/openarmx_ws
MAKEFLAGS="-j2" CMAKE_BUILD_PARALLEL_LEVEL=2 nice -n 10 \
  colcon build --symlink-install --parallel-workers 2 \
  --packages-select openarmx_teleop_bimanual
source install/setup.bash
```

---

## 2. Step 1: Launch the Follower Robot (Must Start First)

For the follower side, it is recommended to use the **V6.1 modular bimanual entry point**, which supports the 4-in-1 unified controller (`unified`, default) or standalone real-time joint controller (`forward_position_controller`), with the gripper running in `topic` mode (`{side}_gripper_forward_position_controller`) by default:

```bash
source ~/openarmx_ws/install/setup.bash

# Example: Follower on can2 (right) / can3 (left), MIT mode + 4-in-1 unified controller
ros2 launch openarmx_bringup bimanual.launch.py \
  right_can_interface:=can2 \
  left_can_interface:=can3 \
  right_gripper_can_interface:=can2 \
  left_gripper_can_interface:=can3 \
  right_control_mode:=mit \
  left_control_mode:=mit \
  execution:=unified \
  gripper_controller_mode:=topic
```

*(To verify the pipeline in simulation / fake hardware, add `use_fake_hardware:=true`; for CSP mode, set `right_control_mode:=csp left_control_mode:=csp`; to launch only the standalone real-time joint controller, set `execution:=forward`.)*

---

## 3. Step 2: Launch Leader Teleoperation

### Mode 1: No Gravity Compensation (Bimanual / Single-Arm)

```bash
source ~/openarmx_ws/install/setup.bash

# Default: bimanual, leader=can0(right)/can1(left), JointReference7 velocity feedforward, with gripper, 100Hz, 1.5s soft start
ros2 launch openarmx_teleop_bimanual teleop_bimanual.launch.py \
  leader_right_can:=can0 \
  leader_left_can:=can1 \
  can_fd:=false \
  arm_command_mode:=commands \
  control_rate_hz:=200
```

**Common Custom Launch Examples:**

```bash
# 1) Switch to pure 7-DOF position commands mode + 200Hz + enable CAN FD
ros2 launch openarmx_teleop_bimanual teleop_bimanual.launch.py \
  leader_right_can:=can0 \
  leader_left_can:=can1 \
  can_fd:=true \
  arm_command_mode:=commands \
  control_rate_hz:=200

# 2) Right arm only without gripper
ros2 launch openarmx_teleop_bimanual teleop_bimanual.launch.py \
  mode:=right_only \
  leader_right_can:=can0 \
  has_gripper:=false
```

### Mode 2: With Gravity Compensation (Bimanual / Right-Only / Left-Only)

No manual URDF generation is needed; `openarmx_integrated_description` is rendered automatically at launch:

```bash
source ~/openarmx_ws/install/setup.bash

# 1) Default: bimanual with gravity compensation (right can0 g_scale=0.7, left can1 g_scale=0.7)
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  right_g_scale:=0.70 \
  left_g_scale:=0.70 \
  kd_damp:=0.05

# 2) Right arm only (with damping and stationary hold lock)
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  mode:=right_only \
  leader_right_can:=can0 \
  right_g_scale:=0.9 \
  kd_damp:=0.15 \
  kp_hold:=2.0 \
  verbose:=true

# 3) Reuse the /robot_description topic published by the follower (skip local xacro)
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  use_robot_description_topic:=true

# 4) Use a custom static URDF file
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  leader_urdf_path:=/path/to/custom.urdf
```

---

## 4. Parameter Reference

### Common Parameters (Supported by Both Launch Files)

| Parameter | Default | Description |
|---|---|---|
| `mode` | `bimanual` | `bimanual` / `right_only` / `left_only` |
| `leader_right_can` / `leader_left_can` | `can0` / `can1` | Leader right/left arm SocketCAN interface |
| `can_fd` | `false` | Whether to enable CAN FD on the leader side |
| `can_recv_timeout_us` | `1500` | Per-cycle CAN receive timeout (microseconds) |
| `has_gripper` | `true` | Whether to initialize Motor 8 (gripper) and publish gripper topics |
| `invert_gripper` | `false` | Whether to invert the gripper direction |
| `follower_right_prefix` / `follower_left_prefix` | `right` / `left` | Follower controller and joint name prefix |
| `follower_arm_controller_suffix` | `forward_position_controller` | Follower 7-DOF arm controller suffix |
| `follower_gripper_controller_suffix` | `gripper_forward_position_controller` | Follower gripper controller suffix (set to `gripper_controller` for the legacy `control_v2` entry point) |
| `arm_command_mode` | `joint_reference` | `joint_reference` (`JointReference7` with velocity feedforward) or `commands` (7-DOF `Float64MultiArray`) |
| `velocity_feedforward_scale` | `1.0` | `JointReference7` velocity feedforward scaling factor (setting to `0.0` effectively disables velocity feedforward) |
| `command_timeout_s` | `0.1` | Validity timeout for `JointReference7` commands (seconds) |
| `control_rate_hz` | `100` | Control loop frequency (Hz) |
| `soft_start_enable` | `true` | Whether to enable S-curve soft-start transition |
| `soft_start_duration_s` | `1.5` | Soft-start transition duration (seconds) |

### Gravity Compensation Parameters (`teleop_bimanual_with_gravitycomp.launch.py`)

| Parameter | Default | Description |
|---|---|---|
| `leader_urdf_path` | `""` | Path to a static URDF file; leave empty to auto-render `openarmx_integrated_description` |
| `use_robot_description_topic` | `false` | When `leader_urdf_path` is empty and this is `true`, wait directly for `/robot_description` |
| `right_g_scale` / `left_g_scale` | `0.9` / `0.8` | Right/left arm gravity compensation factor (`<1.0` slightly sinks, `>1.0` slightly floats; recommended to start tuning from `0.8`) |
| `kd_damp` | `0.0` | Active damping coefficient (increasing slightly helps suppress hand jitter) |
| `kp_hold` | `0.0` | Stationary position hold stiffness (when `>0`, locks position automatically after remaining stationary longer than `hold_settle_ms`) |
| `vel_hold_thresh` | `0.02` | Velocity threshold for stationary detection (rad/s) |
| `hold_settle_ms` | `300` | Duration threshold for stationary detection (ms) |
| `verbose` | `false` | When `true`, prints per-joint `q / qd / tau_g / tau_cmd / tau_meas` every second |

---

## 5. Published & Subscribed Topics

| Direction | Topic | Message Type | Description |
|---|---|---|---|
| Publish | `/{side}_forward_position_controller/joint_reference` | `openarmx_interfaces/msg/JointReference7` | 7-DOF position + velocity feedforward command when `arm_command_mode:=joint_reference` |
| Publish | `/{side}_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 7-DOF position command when `arm_command_mode:=commands` |
| Publish | `/{side}_gripper_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | 1-DOF gripper open/close command (`0.0 ~ 0.044 m`) when `has_gripper:=true` |
| Subscribe | `/joint_states` | `sensor_msgs/msg/JointState` | Used by soft start to read the follower's initial pose |
| Subscribe | `/robot_description` | `std_msgs/msg/String` | Automatically obtains follower URDF joint limits (and optional dynamics model) |

---

## 6. Safety Notes

1. **Start the Follower First, Then the Leader**: Ensure the follower's `controller_manager` and `joint_state_broadcaster` are ready so the teleoperation node can read `/joint_states` and `/robot_description` for soft start and limit protection.
2. **Verify No CAN Port Conflicts**: When all four arms are connected to the same host PC, use `ip link show type can` first to verify the mapping of `can0~can3`. Never open the same CAN port for both a leader arm and a follower arm.
3. **Initial Power-On Tuning for Gravity Compensation**: When using gravity compensation mode for the first time, support the leader arm by hand and start from a lower `g_scale` (e.g., `0.7~0.8`) to verify the compensation direction is correct, keeping the emergency stop switch within reach at all times.
4. **Clean Shutdown**: Pressing `Ctrl+C` automatically sends `kp=0, kd=0, torque=0` to all leader joints and grippers and calls `disable_all_complete()` to fully disable them.

---

## Version

**Current Version**: `V6.1`

---

## License

This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License (CC BY-NC-SA 4.0). Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
