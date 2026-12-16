// Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
//
// Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
// https://www.openarmx.com
//
// This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
// 4.0 International License (CC BY-NC-SA 4.0).
//
// To view a copy of this license, visit:
// http://creativecommons.org/licenses/by-nc-sa/4.0/
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "openarmx_interfaces/msg/joint_reference7.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

#include <openarmx/can/socket/openarmx.hpp>
#include <openarmx/oribot_motor/oribot_motor_constants.hpp>

#include "openarmx_teleop_bimanual/teleop_common.hpp"

using namespace std::chrono_literals;
namespace ot = openarmx_teleop;

class TeleopLeaderNode : public rclcpp::Node {
public:
  TeleopLeaderNode() : Node("teleop_bimanual_node") {
    // Mode & CAN configuration
    this->declare_parameter<std::string>("mode", "bimanual");
    this->declare_parameter<std::string>("leader_right_can", "can0");
    this->declare_parameter<std::string>("leader_left_can", "can1");
    this->declare_parameter<bool>("can_fd", false);
    this->declare_parameter<int>("can_recv_timeout_us", 1500);
    this->declare_parameter<bool>("has_gripper", true);
    this->declare_parameter<bool>("invert_joints", true);
    this->declare_parameter<bool>("invert_gripper", false);

    // Follower protocol configuration
    this->declare_parameter<std::string>("follower_right_prefix", "right");
    this->declare_parameter<std::string>("follower_left_prefix", "left");
    this->declare_parameter<std::string>("follower_arm_controller_suffix",
                                         "forward_position_controller");
    this->declare_parameter<std::string>("follower_gripper_controller_suffix",
                                         "gripper_forward_position_controller");
    this->declare_parameter<std::string>("arm_command_mode", "joint_reference");
    this->declare_parameter<double>("velocity_feedforward_scale", 1.0);
    this->declare_parameter<double>("command_timeout_s", 0.1);
    this->declare_parameter<std::vector<double>>(
        "max_velocity",
        std::vector<double>(ot::DEFAULT_MAX_VELOCITY.begin(), ot::DEFAULT_MAX_VELOCITY.end()));
    this->declare_parameter<double>("gripper_min_m", 0.0);
    this->declare_parameter<double>("gripper_max_m", ot::GRIPPER_MAX_OPEN_M);

    // Control loop, URDF limits & soft-start safety
    this->declare_parameter<int>("control_rate_hz", 100);
    this->declare_parameter<bool>("soft_start_enable", true);
    this->declare_parameter<double>("soft_start_duration_s", 1.5);
    this->declare_parameter<double>("soft_start_wait_js_s", 0.5);
    this->declare_parameter<std::string>("robot_description", "");
    this->declare_parameter<std::string>("robot_description_topic", "/robot_description");

    const std::string mode = this->get_parameter("mode").as_string();
    const std::string leader_right_can = this->get_parameter("leader_right_can").as_string();
    const std::string leader_left_can = this->get_parameter("leader_left_can").as_string();
    can_fd_ = this->get_parameter("can_fd").as_bool();
    can_recv_timeout_us_ = std::max(100, static_cast<int>(this->get_parameter("can_recv_timeout_us").as_int()));
    has_gripper_ = this->get_parameter("has_gripper").as_bool();
    invert_joints_ = this->get_parameter("invert_joints").as_bool();
    invert_gripper_ = this->get_parameter("invert_gripper").as_bool();

    const std::string follower_right_prefix =
        this->get_parameter("follower_right_prefix").as_string();
    const std::string follower_left_prefix =
        this->get_parameter("follower_left_prefix").as_string();
    const std::string arm_ctrl_suffix =
        this->get_parameter("follower_arm_controller_suffix").as_string();
    const std::string gripper_ctrl_suffix =
        this->get_parameter("follower_gripper_controller_suffix").as_string();

    const std::string arm_cmd_mode_str = this->get_parameter("arm_command_mode").as_string();
    if (!ot::parse_arm_command_mode(arm_cmd_mode_str, arm_command_mode_)) {
      throw std::invalid_argument(
          "Invalid arm_command_mode: '" + arm_cmd_mode_str +
          "' (expected 'joint_reference' or 'commands')");
    }

    vel_ff_scale_ = this->get_parameter("velocity_feedforward_scale").as_double();
    command_timeout_s_ = std::max(0.01, this->get_parameter("command_timeout_s").as_double());
    gripper_min_m_ = this->get_parameter("gripper_min_m").as_double();
    gripper_max_m_ = this->get_parameter("gripper_max_m").as_double();

    const auto vmax_vec = this->get_parameter("max_velocity").as_double_array();
    max_velocity_ = ot::DEFAULT_MAX_VELOCITY;
    if (vmax_vec.size() == ot::ARM_DOF) {
      std::copy(vmax_vec.begin(), vmax_vec.end(), max_velocity_.begin());
    }

    const int control_rate_hz = std::max(1, static_cast<int>(this->get_parameter("control_rate_hz").as_int()));
    soft_start_enable_ = this->get_parameter("soft_start_enable").as_bool();
    soft_start_duration_s_ = std::max(0.0, this->get_parameter("soft_start_duration_s").as_double());
    soft_start_wait_js_s_ = std::max(0.0, this->get_parameter("soft_start_wait_js_s").as_double());

    const bool enable_right = (mode == "bimanual" || mode == "right_only");
    const bool enable_left = (mode == "bimanual" || mode == "left_only");
    if (!enable_right && !enable_left) {
      throw std::invalid_argument(
          "Invalid mode: '" + mode + "' (expected 'bimanual', 'right_only', or 'left_only')");
    }

    RCLCPP_INFO(this->get_logger(), "=== OpenArmX 遥操作节点初始化 (无重力补偿) ===");
    RCLCPP_INFO(this->get_logger(),
                "mode=%s, can_fd=%s, has_gripper=%s, arm_command_mode=%s, rate=%dHz",
                mode.c_str(), can_fd_ ? "true" : "false", has_gripper_ ? "true" : "false",
                arm_cmd_mode_str.c_str(), control_rate_hz);
    RCLCPP_INFO(this->get_logger(),
                "invert_joints=%s, invert_gripper=%s, vel_ff_scale=%.2f, soft_start=%s(%.2fs)",
                invert_joints_ ? "true" : "false", invert_gripper_ ? "true" : "false",
                vel_ff_scale_, soft_start_enable_ ? "true" : "false", soft_start_duration_s_);

    if (enable_right) {
      channels_.push_back(init_channel("右臂", leader_right_can, follower_right_prefix,
                                       arm_ctrl_suffix, gripper_ctrl_suffix));
    }
    if (enable_left) {
      channels_.push_back(init_channel("左臂", leader_left_can, follower_left_prefix,
                                       arm_ctrl_suffix, gripper_ctrl_suffix));
    }

    // Load URDF joint bounds if provided directly via parameter, and also subscribe to
    // /robot_description (transient_local) so JointReference7 never exceeds follower limits.
    const std::string urdf_xml_param = this->get_parameter("robot_description").as_string();
    if (!urdf_xml_param.empty()) {
      apply_urdf_bounds(urdf_xml_param);
    }

    const std::string robot_desc_topic =
        this->get_parameter("robot_description_topic").as_string();
    if (!robot_desc_topic.empty()) {
      auto desc_qos = rclcpp::QoS(1).transient_local().reliable();
      robot_desc_sub_ = this->create_subscription<std_msgs::msg::String>(
          robot_desc_topic, desc_qos,
          [this](const std_msgs::msg::String::SharedPtr msg) {
            if (msg && !msg->data.empty()) {
              apply_urdf_bounds(msg->data);
            }
          });
    }

    if (soft_start_enable_) {
      auto js_qos = rclcpp::QoS(10).best_effort();
      joint_state_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
          "/joint_states", js_qos,
          [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            handle_joint_states(msg);
          });
    }

    startup_time_ = this->now();
    last_log_time_ = startup_time_;

    auto control_period = std::chrono::microseconds(1000000 / control_rate_hz);
    control_timer_ =
        this->create_wall_timer(control_period, std::bind(&TeleopLeaderNode::control_callback, this));

    RCLCPP_INFO(this->get_logger(), "遥操作节点就绪，开始控制循环...");
  }

  ~TeleopLeaderNode() {
    RCLCPP_INFO(this->get_logger(), "关闭遥操作节点，释放并失能主动端电机...");
    for (auto &ch : channels_) {
      if (!ch || !ch->bus) {
        continue;
      }
      try {
        release_motor_torque(ch->bus.get(), has_gripper_);
        std::this_thread::sleep_for(10ms);
        if (!ch->bus->disable_all_complete()) {
          RCLCPP_WARN(this->get_logger(), "部分%s电机禁用失败", ch->label.c_str());
        }
        std::this_thread::sleep_for(5ms);
      } catch (const std::exception &e) {
        RCLCPP_ERROR(this->get_logger(), "禁用%s失败: %s", ch->label.c_str(), e.what());
      }
    }
    RCLCPP_INFO(this->get_logger(), "遥操作节点已安全关闭");
  }

private:
  struct LeaderArmChannel {
    std::string label;
    std::string can_interface;
    std::string follower_prefix;
    std::array<std::string, ot::ARM_DOF> joint_names;
    std::unique_ptr<openarmx::can::socket::OpenArmX> bus;
    rclcpp::Publisher<openarmx_interfaces::msg::JointReference7>::SharedPtr arm_ref_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr arm_cmd_pub;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr gripper_pub;
    ot::JointBounds bounds;
    ot::TeleopSoftStart soft_start;
    uint64_t sequence = 0;
    std::array<double, ot::ARM_DOF> last_q{};
    double last_gripper_m = 0.0;
    bool has_valid_sample = false;

    LeaderArmChannel(bool soft_start_en, double soft_start_dur)
        : soft_start(soft_start_en, soft_start_dur) {}
  };

  std::unique_ptr<LeaderArmChannel> init_channel(const std::string &label,
                                                 const std::string &can_iface,
                                                 const std::string &follower_prefix,
                                                 const std::string &arm_ctrl_suffix,
                                                 const std::string &gripper_ctrl_suffix) {
    auto ch = std::make_unique<LeaderArmChannel>(soft_start_enable_, soft_start_duration_s_);
    ch->label = label;
    ch->can_interface = can_iface;
    ch->follower_prefix = follower_prefix;
    ch->joint_names = ot::build_arm_joint_names(follower_prefix);

    RCLCPP_INFO(this->get_logger(), "初始化主动端%s (CAN=%s, fd=%s)...",
                label.c_str(), can_iface.c_str(), can_fd_ ? "true" : "false");

    ch->bus = std::make_unique<openarmx::can::socket::OpenArmX>(can_iface, can_fd_);
    const auto arm_types = ot::default_arm_motor_types();
    const auto arm_ids = ot::default_arm_motor_ids();
    ch->bus->init_arm_motors(arm_types, arm_ids, arm_ids);

    if (has_gripper_) {
      ch->bus->init_gripper_motor(ot::DEFAULT_GRIPPER_MOTOR_TYPE, ot::DEFAULT_GRIPPER_MOTOR_ID,
                                  ot::DEFAULT_GRIPPER_MOTOR_ID);
    }

    ch->bus->set_callback_mode_all(openarmx::oribot_motor::CallbackMode::STATE);
    if (!ch->bus->disable_all_complete()) {
      RCLCPP_WARN(this->get_logger(), "部分%s电机初始失能确认失败", label.c_str());
    }

    // Create follower publishers
    const rclcpp::QoS pub_qos(10);
    if (arm_command_mode_ == ot::ArmCommandMode::JOINT_REFERENCE) {
      const std::string topic =
          ot::build_controller_topic(follower_prefix, arm_ctrl_suffix, "joint_reference");
      ch->arm_ref_pub =
          this->create_publisher<openarmx_interfaces::msg::JointReference7>(topic, pub_qos);
      RCLCPP_INFO(this->get_logger(), "从动端%s臂话题 (JointReference7): %s",
                  label.c_str(), topic.c_str());
    } else {
      const std::string topic =
          ot::build_controller_topic(follower_prefix, arm_ctrl_suffix, "commands");
      ch->arm_cmd_pub =
          this->create_publisher<std_msgs::msg::Float64MultiArray>(topic, pub_qos);
      RCLCPP_INFO(this->get_logger(), "从动端%s臂话题 (Float64MultiArray 7-DOF): %s",
                  label.c_str(), topic.c_str());
    }

    if (has_gripper_) {
      const std::string g_topic =
          ot::build_controller_topic(follower_prefix, gripper_ctrl_suffix, "commands");
      ch->gripper_pub =
          this->create_publisher<std_msgs::msg::Float64MultiArray>(g_topic, pub_qos);
      RCLCPP_INFO(this->get_logger(), "从动端%s夹爪话题 (Float64MultiArray 1-DOF): %s",
                  label.c_str(), g_topic.c_str());
    }

    return ch;
  }

  void apply_urdf_bounds(const std::string &urdf_xml) {
    const auto model = urdf::parseURDF(urdf_xml);
    if (!model) {
      RCLCPP_WARN(this->get_logger(), "解析 URDF 失败，无法加载关节限位保护");
      return;
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (auto &ch : channels_) {
      const auto bounds = ot::extract_joint_bounds_from_urdf_model(model, ch->joint_names);
      if (bounds.valid) {
        ch->bounds = bounds;
        RCLCPP_INFO(this->get_logger(), "已从 URDF 加载%s 7 轴关节限位保护", ch->label.c_str());
      }
    }
  }

  void handle_joint_states(const sensor_msgs::msg::JointState::SharedPtr &msg) {
    if (!msg || msg->name.size() != msg->position.size()) {
      return;
    }
    std::unordered_map<std::string, double> pos_map;
    pos_map.reserve(msg->name.size());
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      pos_map[msg->name[i]] = msg->position[i];
    }

    std::lock_guard<std::mutex> lock(state_mutex_);
    for (auto &ch : channels_) {
      if (ch->soft_start.has_follower_initial()) {
        continue;
      }
      std::array<double, ot::ARM_DOF> q_init{};
      bool all_found = true;
      for (std::size_t i = 0; i < ot::ARM_DOF; ++i) {
        auto it = pos_map.find(ch->joint_names[i]);
        if (it == pos_map.end() || !std::isfinite(it->second)) {
          all_found = false;
          break;
        }
        q_init[i] = it->second;
      }
      if (all_found) {
        ch->soft_start.set_follower_initial(q_init);
        RCLCPP_INFO(this->get_logger(),
                    "已获取从动端%s初始位姿，启用软启动平滑接管 (%.2fs)",
                    ch->label.c_str(), soft_start_duration_s_);
      }
    }
  }

  void control_callback() {
    const rclcpp::Time now = this->now();
    const double now_s = now.seconds();

    // Optionally wait briefly for follower /joint_states so soft-start can capture initial pose
    if (soft_start_enable_ && !soft_start_wait_done_) {
      bool all_ready = true;
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (const auto &ch : channels_) {
          if (!ch->soft_start.has_follower_initial()) {
            all_ready = false;
            break;
          }
        }
      }
      if (all_ready) {
        soft_start_wait_done_ = true;
      } else if ((now - startup_time_).seconds() < soft_start_wait_js_s_) {
        return;
      } else {
        soft_start_wait_done_ = true;
        RCLCPP_WARN(this->get_logger(),
                    "等待 /joint_states 超时 (%.2fs)，将直接进入发布（仍受从动端控制器速度限幅保护）",
                    soft_start_wait_js_s_);
      }
    }

    for (auto &ch : channels_) {
      try {
        step_channel(*ch, now, now_s);
      } catch (const std::exception &e) {
        RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                              "%s控制循环异常: %s", ch->label.c_str(), e.what());
      }
    }

    if ((now - last_log_time_).seconds() >= 1.0) {
      for (const auto &ch : channels_) {
        if (ch->has_valid_sample) {
          log_channel_state(*ch);
        }
      }
      last_log_time_ = now;
    }
  }

  void step_channel(LeaderArmChannel &ch, const rclcpp::Time &now, double now_s) {
    if (!ch.bus) {
      return;
    }

    ch.bus->refresh_all();
    ch.bus->recv_all(can_recv_timeout_us_);

    const auto arm_motors = ch.bus->get_arm().get_motors();
    if (arm_motors.size() != ot::ARM_DOF) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                           "%s关节电机数量异常: %zu (期望 7)", ch.label.c_str(), arm_motors.size());
      return;
    }

    const double joint_sign = invert_joints_ ? -1.0 : 1.0;
    std::array<double, ot::ARM_DOF> q_leader{};
    std::array<double, ot::ARM_DOF> dq_leader{};
    for (std::size_t i = 0; i < ot::ARM_DOF; ++i) {
      q_leader[i] = joint_sign * arm_motors[i]->get_position();
      dq_leader[i] = joint_sign * arm_motors[i]->get_velocity();
    }

    std::array<double, ot::ARM_DOF> q_out{};
    std::array<double, ot::ARM_DOF> dq_out{};
    ot::JointBounds bounds;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      bounds = ch.bounds;
      ch.soft_start.apply(now_s, q_leader, dq_leader, q_out, dq_out);
    }

    if (arm_command_mode_ == ot::ArmCommandMode::JOINT_REFERENCE) {
      ++ch.sequence;
      const auto msg = ot::make_joint_reference_msg(
          ch.joint_names, now, ch.sequence, command_timeout_s_, q_out, dq_out, bounds,
          max_velocity_, vel_ff_scale_);
      ch.arm_ref_pub->publish(msg);
      ch.last_q = msg.position;
    } else {
      const auto msg = ot::make_arm_commands_msg(q_out, bounds);
      ch.arm_cmd_pub->publish(msg);
      std::copy(msg.data.begin(), msg.data.end(), ch.last_q.begin());
    }

    if (has_gripper_ && ch.gripper_pub) {
      const auto gripper_motors = ch.bus->get_gripper().get_motors();
      if (!gripper_motors.empty()) {
        const double gripper_m = ot::motor_radians_to_gripper_m(
            gripper_motors[0]->get_position(), invert_gripper_, gripper_min_m_, gripper_max_m_);
        ch.gripper_pub->publish(ot::make_gripper_command_msg(gripper_m));
        ch.last_gripper_m = gripper_m;
      }
    }

    ch.has_valid_sample = true;
  }

  void log_channel_state(const LeaderArmChannel &ch) {
    std::string pos_str = ch.label + " q=[";
    for (std::size_t i = 0; i < ot::ARM_DOF; ++i) {
      char buf[32];
      std::snprintf(buf, sizeof(buf), "%.3f", ch.last_q[i]);
      pos_str += buf;
      if (i + 1 < ot::ARM_DOF) {
        pos_str += ", ";
      }
    }
    pos_str += "]";
    if (has_gripper_) {
      char gbuf[32];
      std::snprintf(gbuf, sizeof(gbuf), " gripper=%.4fm", ch.last_gripper_m);
      pos_str += gbuf;
    }
    RCLCPP_INFO(this->get_logger(), "%s", pos_str.c_str());
  }

  void release_motor_torque(openarmx::can::socket::OpenArmX *arm, bool release_gripper) {
    if (!arm) {
      return;
    }
    using openarmx::oribot_motor::MotionControlParam;

    std::vector<MotionControlParam> arm_commands;
    for (auto *motor : arm->get_arm().get_motors()) {
      MotionControlParam param{};
      param.position = motor->get_position();
      param.velocity = 0.0;
      param.torque = 0.0;
      param.kp = 0.0;
      param.kd = 0.0;
      arm_commands.push_back(param);
    }
    if (!arm_commands.empty()) {
      arm->get_arm().send_motion_control_commands(arm_commands);
    }

    if (release_gripper) {
      std::vector<MotionControlParam> gripper_commands;
      for (auto *motor : arm->get_gripper().get_motors()) {
        MotionControlParam param{};
        param.position = motor->get_position();
        param.velocity = 0.0;
        param.torque = 0.0;
        param.kp = 0.0;
        param.kd = 0.0;
        gripper_commands.push_back(param);
      }
      if (!gripper_commands.empty()) {
        arm->get_gripper().send_motion_control_commands(gripper_commands);
      }
    }
  }

  bool can_fd_ = false;
  int can_recv_timeout_us_ = 1500;
  bool has_gripper_ = true;
  bool invert_joints_ = true;
  bool invert_gripper_ = false;
  ot::ArmCommandMode arm_command_mode_ = ot::ArmCommandMode::JOINT_REFERENCE;
  double vel_ff_scale_ = 1.0;
  double command_timeout_s_ = 0.1;
  double gripper_min_m_ = 0.0;
  double gripper_max_m_ = ot::GRIPPER_MAX_OPEN_M;
  std::array<double, ot::ARM_DOF> max_velocity_ = ot::DEFAULT_MAX_VELOCITY;

  bool soft_start_enable_ = true;
  double soft_start_duration_s_ = 1.5;
  double soft_start_wait_js_s_ = 0.5;
  bool soft_start_wait_done_ = false;

  std::mutex state_mutex_;
  std::vector<std::unique_ptr<LeaderArmChannel>> channels_;

  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_desc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::Time startup_time_;
  rclcpp::Time last_log_time_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<TeleopLeaderNode>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("teleop_bimanual_node"), "致命错误: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
