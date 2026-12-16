# OpenArmX 主从遥操作包 (`openarmx_teleop_bimanual`)

[English](README.md) | 简体中文

**版本**：`V6.1`

本包用于实现 **OpenArmX V6.1**（ORIBOT 电机 + 模块化/四合一控制器架构）的**主从双臂/单臂遥操作**，提供两种运行模式：

1. **无重力补偿模式（`teleop_bimanual.launch.py`）**：主动端电机保持完全失能（零阻力自由拖动），支持双臂或单臂实时驱动从动端。
2. **带重力补偿模式（`teleop_bimanual_with_gravitycomp.launch.py`）**：主动端电机使能并基于 OpenArmX URDF 实时计算重力补偿、阻尼与静止保持力矩，实现轻盈的“无重力”拖动体验。

---

## 与 OpenArmX V6.1 架构的对接说明

- **电机 SDK**：使用新版 `openarmx_can` 的 `openarmx::oribot_motor`（`OB04 / OB03 / OB00`，ID `1~7` 关节 + `8` 夹爪），支持 `can_fd` 参数化配置。
- **从动端解耦协议（兼容四合一控制器 `unified` 模式）**：
  - **7 轴机械臂**（两种协议通过 `arm_command_mode` 切换）：
    - `joint_reference`（**默认推荐**）：发布 `openarmx_interfaces/msg/JointReference7` 到 `/{side}_forward_position_controller/joint_reference`，同步传递关节位置 `q`、速度前馈 `dq`、时间戳与序号，自动根据 URDF 限位与最大速度做保护，充分发挥从动端 RNEA 动力学前馈平顺性。
    - `commands`（轻量兼容模式）：发布 **7 维** `std_msgs/msg/Float64MultiArray` 到 `/{side}_forward_position_controller/commands`。
  - **1 轴独立夹爪**（当 `has_gripper:=true` 时）：
    - 发布 **1 维** `std_msgs/msg/Float64MultiArray` 到 `/{side}_gripper_forward_position_controller/commands`（`0.0 ~ 0.044 m`；若使用旧 `openarmx.control_v2.launch.py` 入口，可将 `follower_gripper_controller_suffix:=gripper_controller`）。
  - **自动联动四合一 Mux**：当从动端运行在 `execution:=unified`（四合一）模式时，以上任一臂话题有输出都会自动触发 `openarmx_controller_mux` 切换到关节实时控制通道，无需手动切控制器。
- **启动软过渡（防跳变）**：默认开启 `soft_start_enable:=true`，启动时自动读取 `/joint_states` 中从动端当前位姿，若主从姿态存在偏差，会在 `soft_start_duration_s`（默认 `1.5s`）内通过 S 曲线平滑过渡到主臂位置，避免开机瞬间猛甩。
- **重力补偿自动模型**：默认自动通过 `xacro` 渲染新版 `openarmx_integrated_description/urdf/robot/openarmx.urdf.xacro`（**不再需要手动生成 `/tmp/v10_bimanual.urdf`**）。当 `has_gripper:=true` 时，KDL 动力学链终点自动指向 `openarmx_{left,right}_hand`，完整计入新版模块化 URDF 中拆分出来的 8 号电机与夹爪重力矩。

---

## 系统拓扑（四臂同机示例）

> **注意**：主动端与从动端必须使用**不同的 CAN 接口**，切勿将主臂和从臂配到同一个 CAN 口。

```text
主动端（Leader，本包直连 CAN）                  从动端（Follower，ros2_control + 四合一 Mux）
┌───────────────────────────┐                  ┌─────────────────────────────────────────────┐
│ 右臂 (can0) 7关节 + 夹爪   │ ─JointReference7─→ /right_forward_position_controller/joint_reference
│                           │ ─Float64(1-DOF)──→ /right_gripper_forward_position_controller/commands
├───────────────────────────┤                  ├─────────────────────────────────────────────┤
│ 左臂 (can1) 7关节 + 夹爪   │ ─JointReference7─→ /left_forward_position_controller/joint_reference
│                           │ ─Float64(1-DOF)──→ /left_gripper_forward_position_controller/commands
└───────────────────────────┘                  └─────────────────────────────────────────────┘
```

---

## 一、编译

```bash
cd ~/openarmx_ws
MAKEFLAGS="-j2" CMAKE_BUILD_PARALLEL_LEVEL=2 nice -n 10 \
  colcon build --symlink-install --parallel-workers 2 \
  --packages-select openarmx_teleop_bimanual
source install/setup.bash
```

---

## 二、步骤 1：启动从动端机器人（必先启动）

从动端推荐使用 **V6.1 模块化双臂入口**，支持四合一（`unified`，默认）或单独关节实时控制器（`forward_position_controller`），且夹爪默认运行在 `topic` 模式（`{side}_gripper_forward_position_controller`）：

```bash
source ~/openarmx_ws/install/setup.bash

# 示例：从动端接在 can2(右) / can3(左)，MIT 模式 + 四合一控制器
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

*(若在仿真/假硬件下验证链路，可加 `use_fake_hardware:=true`；若用 CSP 模式可将 `right_control_mode:=csp left_control_mode:=csp`；若只想单独启动关节实时控制器可将 `execution:=forward`。)*

---

## 三、步骤 2：启动主动端遥操作

### 模式一：无重力补偿（双臂 / 单臂）

```bash
source ~/openarmx_ws/install/setup.bash

# 默认：双臂、leader=can0(右)/can1(左)、JointReference7 速度前馈、带夹爪、100Hz、软启动 1.5s
ros2 launch openarmx_teleop_bimanual teleop_bimanual.launch.py \
  leader_right_can:=can0 \
  leader_left_can:=can1 \
  can_fd:=false \
  arm_command_mode:=commands \
  control_rate_hz:=200
```

**常用自定义启动示例：**

```bash
# 1) 切回纯 7 维位置 commands 模式 + 200Hz + 启用 CAN FD
ros2 launch openarmx_teleop_bimanual teleop_bimanual.launch.py \
  leader_right_can:=can0 \
  leader_left_can:=can1 \
  can_fd:=true \
  arm_command_mode:=commands \
  control_rate_hz:=200

# 2) 仅右臂且不带夹爪
ros2 launch openarmx_teleop_bimanual teleop_bimanual.launch.py \
  mode:=right_only \
  leader_right_can:=can0 \
  has_gripper:=false
```

### 模式二：带重力补偿（双臂 / 单右臂 / 单左臂）

无需手动生成 URDF 文件，启动时会自动渲染 `openarmx_integrated_description`：

```bash
source ~/openarmx_ws/install/setup.bash

# 1) 默认：双臂带重力补偿 (右臂 can0 g_scale=0.7，左臂 can1 g_scale=0.7)
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  right_g_scale:=0.70 \
  left_g_scale:=0.70 \
  kd_damp:=0.05

# 2) 仅启动右臂（带阻尼与静止锁位）
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  mode:=right_only \
  leader_right_can:=can0 \
  right_g_scale:=0.9 \
  kd_damp:=0.15 \
  kp_hold:=2.0 \
  verbose:=true

# 3) 直接复用从动端发布的 /robot_description 话题（不再本地跑 xacro）
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  use_robot_description_topic:=true

# 4) 使用自定义静态 URDF 文件
ros2 launch openarmx_teleop_bimanual teleop_bimanual_with_gravitycomp.launch.py \
  leader_urdf_path:=/path/to/custom.urdf
```

---

## 四、参数一览

### 通用参数（两个 Launch 均支持）

| 参数名 | 默认值 | 说明 |
|---|---|---|
| `mode` | `bimanual` | `bimanual` / `right_only` / `left_only` |
| `leader_right_can` / `leader_left_can` | `can0` / `can1` | 主动端右/左臂 SocketCAN 接口 |
| `can_fd` | `false` | 主动端是否启用 CAN FD |
| `can_recv_timeout_us` | `1500` | 单周期 CAN 接收超时（微秒） |
| `has_gripper` | `true` | 是否初始化 8 号夹爪电机并发布夹爪话题 |
| `invert_gripper` | `false` | 是否反转夹爪方向 |
| `follower_right_prefix` / `follower_left_prefix` | `right` / `left` | 从动端控制器与关节名前缀 |
| `follower_arm_controller_suffix` | `forward_position_controller` | 从动端 7 轴臂控制器后缀 |
| `follower_gripper_controller_suffix` | `gripper_forward_position_controller` | 从动端夹爪控制器后缀（旧 `control_v2` 入口改 `gripper_controller`） |
| `arm_command_mode` | `joint_reference` | `joint_reference`（`JointReference7` 带速度前馈）或 `commands`（7 维 `Float64MultiArray`） |
| `velocity_feedforward_scale` | `1.0` | `JointReference7` 速度前馈缩放系数（设为 `0.0` 等效关闭速度前馈） |
| `command_timeout_s` | `0.1` | `JointReference7` 有效超时（秒） |
| `control_rate_hz` | `100` | 控制循环频率（Hz） |
| `soft_start_enable` | `true` | 是否开启启动 S 曲线软过渡 |
| `soft_start_duration_s` | `1.5` | 启动软过渡时长（秒） |

### 重力补偿专属参数（`teleop_bimanual_with_gravitycomp.launch.py`）

| 参数名 | 默认值 | 说明 |
|---|---|---|
| `leader_urdf_path` | `""` | 指定静态 URDF 文件路径；留空则自动渲染 `openarmx_integrated_description` |
| `use_robot_description_topic` | `false` | 当 `leader_urdf_path` 为空且本项为 `true` 时，直接等待 `/robot_description` |
| `right_g_scale` / `left_g_scale` | `0.9` / `0.8` | 右/左臂重力补偿系数（`<1.0` 略下沉，`>1.0` 略上浮，建议从 `0.8` 起调） |
| `kd_damp` | `0.0` | 主动阻尼系数（适当增大可抑制手部抖动） |
| `kp_hold` | `0.0` | 静止位置保持刚度（`>0` 时静止超过 `hold_settle_ms` 自动锁位） |
| `vel_hold_thresh` | `0.02` | 静止判定速度阈值（rad/s） |
| `hold_settle_ms` | `300` | 静止判定持续时间（ms） |
| `verbose` | `false` | 为 `true` 时每秒打印各关节 `q / qd / tau_g / tau_cmd / tau_meas` |

---

## 五、发布与订阅话题

| 方向 | 话题 | 消息类型 | 说明 |
|---|---|---|---|
| 发布 | `/{side}_forward_position_controller/joint_reference` | `openarmx_interfaces/msg/JointReference7` | `arm_command_mode:=joint_reference` 时的 7 轴位置+速度前馈指令 |
| 发布 | `/{side}_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `arm_command_mode:=commands` 时的 7 轴位置指令 |
| 发布 | `/{side}_gripper_forward_position_controller/commands` | `std_msgs/msg/Float64MultiArray` | `has_gripper:=true` 时的 1 轴夹爪开合指令（`0.0 ~ 0.044 m`） |
| 订阅 | `/joint_states` | `sensor_msgs/msg/JointState` | 用于软启动获取从动端初始位姿 |
| 订阅 | `/robot_description` | `std_msgs/msg/String` | 自动获取从动端 URDF 关节限位（及可选动力学模型） |

---

## 六、安全注意事项

1. **先启从动端，再启主动端**：确保从动端 `controller_manager`、`joint_state_broadcaster` 已就绪，这样遥操作节点可以读取 `/joint_states` 与 `/robot_description` 做软启动和限位保护。
2. **确认 CAN 端口无冲突**：四臂连接在同一台工控机上时，先用 `ip link show type can` 核对 `can0~can3` 对应关系，严禁主臂和从臂打开同一个 CAN 口。
3. **重力补偿首次上电调参**：首次使用带重力补偿模式时，请扶住主臂并从较小 `g_scale`（如 `0.7~0.8`）开始验证补偿方向是否正确，随时准备好急停开关。
4. **正常退出**：按 `Ctrl+C` 后节点会自动向主动端所有关节与夹爪下发 `kp=0, kd=0, torque=0` 并执行 `disable_all_complete()` 完全失能。

---

## 版本

**当前版本**：`V6.1`

---

## 许可证

本作品采用知识共享 署名-非商业性使用-相同方式共享 4.0 国际许可协议 (CC BY-NC-SA 4.0)。版权所有 (c) 2026 成都长数机器人有限公司。
