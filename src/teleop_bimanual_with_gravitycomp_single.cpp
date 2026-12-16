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
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <sstream>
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

#include "openarmx_teleop_bimanual/dynamics.hpp"
#include "openarmx_teleop_bimanual/teleop_common.hpp"

using namespace std::chrono_literals;
namespace ot = openarmx_teleop;

class TeleopLeaderWithGravitySingle : public rclcpp::Node {
public:
  TeleopLeaderWithGravitySingle() : Node("teleop_bimanual_with_gravity_single") {
    // Core hardware & model params
    this->declare_parameter<std::string>("arm_side", "right_arm");
    this->declare_parameter<std::string>("leader_can", "can0");
    this->declare_parameter<bool>("can_fd", false);
    this->declare_parameter<int>("can_recv_timeout_us", 1500);
    this->declare_parameter<bool>("has_gripper", true);
    this->declare_parameter<bool>("invert_gripper", false);
    this->declare_parameter<std::string>("leader_urdf_path", "");
    this->declare_parameter<std::string>("robot_description", "");
    this->declare_parameter<std::string>("robot_description_topic", "/robot_description");
    this->declare_parameter<double>("urdf_wait_timeout_s", 5.0);
    this->declare_parameter<std::string>("root_link", "");
    this->declare_parameter<std::string>("leaf_link", "");

    // Follower protocol params
    this->declare_parameter<std::string>("follower_prefix", "right");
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

    // Control loop & soft-start params
    this->declare_parameter<int>("control_rate_hz", 100);
    this->declare_parameter<bool>("soft_start_enable", true);
    this->declare_parameter<double>("soft_start_duration_s", 1.5);
    this->declare_parameter<double>("soft_start_wait_js_s", 0.5);

    // Gravity compensation params
    this->declare_parameter<bool>("verbose", false);
    this->declare_parameter<double>("g_scale", 0.9);
    this->declare_parameter<double>("kd_damp", 0.0);
    this->declare_parameter<double>("kp_hold", 0.0);
    this->declare_parameter<double>("vel_hold_thresh", 0.02);
    this->declare_parameter<int>("hold_settle_ms", 300);
    this->declare_parameter<std::vector<double>>("gdir", {0.0, -9.81, 0.0});
    this->declare_parameter<std::vector<double>>(
        "dir_signs", {-1.0, -1.0, -1.0, -1.0, -1.0, -1.0, -1.0});
    this->declare_parameter<std::vector<double>>(
        "tau_limits", {10.0, 10.0, 5.0, 5.0, 2.0, 2.0, 2.0});

    arm_side_ = this->get_parameter("arm_side").as_string();
    const std::string can = this->get_parameter("leader_can").as_string();
    can_fd_ = this->get_parameter("can_fd").as_bool();
    can_recv_timeout_us_ =
        std::max(100, static_cast<int>(this->get_parameter("can_recv_timeout_us").as_int()));
    has_gripper_ = this->get_parameter("has_gripper").as_bool();
    invert_gripper_ = this->get_parameter("invert_gripper").as_bool();
    const std::string urdf_path = this->get_parameter("leader_urdf_path").as_string();
    const std::string urdf_xml_param = this->get_parameter("robot_description").as_string();
    const std::string urdf_topic = this->get_parameter("robot_description_topic").as_string();
    const double urdf_wait_timeout_s =
        std::max(0.5, this->get_parameter("urdf_wait_timeout_s").as_double());

    follower_prefix_ = this->get_parameter("follower_prefix").as_string();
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

    const int control_rate_hz =
        std::max(1, static_cast<int>(this->get_parameter("control_rate_hz").as_int()));
    soft_start_enable_ = this->get_parameter("soft_start_enable").as_bool();
    soft_start_duration_s_ = std::max(0.0, this->get_parameter("soft_start_duration_s").as_double());
    soft_start_wait_js_s_ = std::max(0.0, this->get_parameter("soft_start_wait_js_s").as_double());
    soft_start_ = ot::TeleopSoftStart(soft_start_enable_, soft_start_duration_s_);

    g_scale_ = this->get_parameter("g_scale").as_double();
    kd_damp_ = this->get_parameter("kd_damp").as_double();
    kp_hold_ = this->get_parameter("kp_hold").as_double();
    vel_hold_thresh_ = this->get_parameter("vel_hold_thresh").as_double();
    hold_settle_ms_ = static_cast<int>(this->get_parameter("hold_settle_ms").as_int());
    verbose_ = this->get_parameter("verbose").as_bool();

    const auto gdir_vec = this->get_parameter("gdir").as_double_array();
    if (gdir_vec.size() == 3) {
      gx_ = gdir_vec[0];
      gy_ = gdir_vec[1];
      gz_ = gdir_vec[2];
    }

    dir_signs_ = this->get_parameter("dir_signs").as_double_array();
    if (dir_signs_.size() != ot::ARM_DOF) {
      dir_signs_.assign(ot::ARM_DOF, -1.0);
    }
    tau_limits_ = this->get_parameter("tau_limits").as_double_array();
    if (tau_limits_.size() != ot::ARM_DOF) {
      tau_limits_ = {10.0, 10.0, 5.0, 5.0, 2.0, 2.0, 2.0};
    }
    joint_offsets_.assign(ot::ARM_DOF, 0.0);

    // Resolve KDL chain endpoints.
    // Note: in OpenArmX modular URDF, Motor 8 + gripper inertial live on openarmx_{side}_hand
    // (fixed joint attached to link7). When has_gripper=true, terminating at *_hand keeps 7 DOF
    // while accurately including the gripper's gravity torque.
    std::string side_token;
    if (arm_side_ == "right_arm") {
      side_token = "right";
    } else if (arm_side_ == "left_arm") {
      side_token = "left";
    } else {
      throw std::runtime_error("arm_side 必须是 right_arm 或 left_arm, 当前: " + arm_side_);
    }

    std::string root_link = this->get_parameter("root_link").as_string();
    std::string leaf_link = this->get_parameter("leaf_link").as_string();
    if (root_link.empty()) {
      root_link = "openarmx_" + side_token + "_link0";
    }
    const bool auto_leaf = leaf_link.empty();
    if (auto_leaf) {
      leaf_link = has_gripper_ ? ("openarmx_" + side_token + "_hand")
                               : ("openarmx_" + side_token + "_link7");
    }

    follower_joint_names_ = ot::build_arm_joint_names(follower_prefix_);

    RCLCPP_INFO(get_logger(), "=== OpenArmX Teleop Leader Single + GravityComp 初始化 ===");
    RCLCPP_INFO(get_logger(),
                "arm_side=%s, can=%s, can_fd=%s, has_gripper=%s, arm_command_mode=%s, rate=%dHz",
                arm_side_.c_str(), can.c_str(), can_fd_ ? "true" : "false",
                has_gripper_ ? "true" : "false", arm_cmd_mode_str.c_str(), control_rate_hz);
    RCLCPP_INFO(get_logger(), "g_scale=%.3f, kd=%.3f, kp=%.3f, gdir=[%.3f, %.3f, %.3f]",
                g_scale_, kd_damp_, kp_hold_, gx_, gy_, gz_);

    // Initialize KDL Dynamics (priority: leader_urdf_path -> robot_description param -> /robot_description topic)
    init_dynamics(urdf_path, urdf_xml_param, urdf_topic, urdf_wait_timeout_s,
                  root_link, leaf_link, auto_leaf, side_token);

    // Initialize ORIBOT CAN bus & motors
    try {
      RCLCPP_INFO(get_logger(), "初始化主动端单臂 OpenArmX: %s (fd=%s)",
                  can.c_str(), can_fd_ ? "true" : "false");
      arm_bus_ = std::make_unique<openarmx::can::socket::OpenArmX>(can, can_fd_);

      const auto motor_types = ot::default_arm_motor_types();
      const auto ids = ot::default_arm_motor_ids();
      arm_bus_->init_arm_motors(motor_types, ids, ids);

      if (has_gripper_) {
        arm_bus_->init_gripper_motor(ot::DEFAULT_GRIPPER_MOTOR_TYPE, ot::DEFAULT_GRIPPER_MOTOR_ID,
                                     ot::DEFAULT_GRIPPER_MOTOR_ID);
      }

      arm_bus_->set_callback_mode_all(openarmx::oribot_motor::CallbackMode::STATE);

      RCLCPP_INFO(get_logger(), "使能该臂的所有电机...");
      if (!arm_bus_->enable_all()) {
        throw std::runtime_error("Failed to enable all motors on " + can);
      }
      std::this_thread::sleep_for(50ms);
      arm_bus_->recv_all(1000);
      std::this_thread::sleep_for(50ms);
      arm_bus_->set_callback_mode_all(openarmx::oribot_motor::CallbackMode::STATE);

      // Keep leader gripper free to drag (kp=0, kd=0)
      if (has_gripper_) {
        std::vector<openarmx::oribot_motor::MotionControlParam> gripper_cmds;
        for (auto *motor : arm_bus_->get_gripper().get_motors()) {
          openarmx::oribot_motor::MotionControlParam p{};
          p.position = motor->get_position();
          p.velocity = 0.0;
          p.torque = 0.0;
          p.kp = 0.0;
          p.kd = 0.0;
          gripper_cmds.push_back(p);
        }
        if (!gripper_cmds.empty()) {
          arm_bus_->get_gripper().send_motion_control_commands(gripper_cmds);
        }
      }
    } catch (const std::exception &e) {
      RCLCPP_FATAL(get_logger(), "初始化单臂 OpenArmX 失败: %s", e.what());
      throw;
    }

    // Allocate runtime buffers
    const size_t nj = arm_bus_->get_arm().get_motors().size();
    q_.assign(nj, 0.0);
    qd_.assign(nj, 0.0);
    tau_g_.assign(nj, 0.0);
    tau_damp_.assign(nj, 0.0);
    tau_hold_.assign(nj, 0.0);
    tau_meas_.assign(nj, 0.0);
    hold_target_.assign(nj, 0.0);

    start_time_ = std::chrono::steady_clock::now();
    last_hz_display_ = start_time_;
    last_unsteady_time_ = start_time_;
    ros_startup_time_ = this->now();

    // Follower publishers
    const rclcpp::QoS pub_qos(10);
    if (arm_command_mode_ == ot::ArmCommandMode::JOINT_REFERENCE) {
      const std::string topic =
          ot::build_controller_topic(follower_prefix_, arm_ctrl_suffix, "joint_reference");
      follower_ref_pub_ =
          create_publisher<openarmx_interfaces::msg::JointReference7>(topic, pub_qos);
      RCLCPP_INFO(get_logger(), "从动端臂话题 (JointReference7): %s", topic.c_str());
    } else {
      const std::string topic =
          ot::build_controller_topic(follower_prefix_, arm_ctrl_suffix, "commands");
      follower_cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(topic, pub_qos);
      RCLCPP_INFO(get_logger(), "从动端臂话题 (Float64MultiArray 7-DOF): %s", topic.c_str());
    }

    if (has_gripper_) {
      const std::string g_topic =
          ot::build_controller_topic(follower_prefix_, gripper_ctrl_suffix, "commands");
      follower_gripper_pub_ =
          create_publisher<std_msgs::msg::Float64MultiArray>(g_topic, pub_qos);
      RCLCPP_INFO(get_logger(), "从动端夹爪话题 (Float64MultiArray 1-DOF): %s", g_topic.c_str());
    }

    if (soft_start_enable_) {
      auto js_qos = rclcpp::QoS(10).best_effort();
      joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
          "/joint_states", js_qos,
          [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
            handle_joint_states(msg);
          });
    }

    auto period = std::chrono::microseconds(1000000 / control_rate_hz);
    timer_ = create_wall_timer(period, std::bind(&TeleopLeaderWithGravitySingle::controlLoop, this));

    RCLCPP_INFO(get_logger(), "TeleopLeaderWithGravitySingle 初始化完成");
  }

  ~TeleopLeaderWithGravitySingle() {
    RCLCPP_INFO(get_logger(), "关闭 TeleopLeaderWithGravitySingle，放松并失能电机...");
    if (arm_bus_) {
      try {
        using openarmx::oribot_motor::MotionControlParam;
        std::vector<MotionControlParam> arm_cmds;
        for (auto *m : arm_bus_->get_arm().get_motors()) {
          MotionControlParam p{};
          p.position = m->get_position();
          p.velocity = 0.0;
          p.torque = 0.0;
          p.kp = 0.0;
          p.kd = 0.0;
          arm_cmds.push_back(p);
        }
        if (!arm_cmds.empty()) {
          arm_bus_->get_arm().send_motion_control_commands(arm_cmds);
        }

        if (has_gripper_) {
          std::vector<MotionControlParam> gripper_cmds;
          for (auto *m : arm_bus_->get_gripper().get_motors()) {
            MotionControlParam p{};
            p.position = m->get_position();
            p.velocity = 0.0;
            p.torque = 0.0;
            p.kp = 0.0;
            p.kd = 0.0;
            gripper_cmds.push_back(p);
          }
          if (!gripper_cmds.empty()) {
            arm_bus_->get_gripper().send_motion_control_commands(gripper_cmds);
          }
        }

        std::this_thread::sleep_for(10ms);
        if (!arm_bus_->disable_all_complete()) {
          RCLCPP_WARN(get_logger(), "部分电机完全失能失败");
        }
      } catch (...) {
      }
    }
  }

private:
  void init_dynamics(const std::string &urdf_path, const std::string &urdf_xml_param,
                     const std::string &urdf_topic, double wait_timeout_s,
                     const std::string &root_link, const std::string &leaf_link,
                     bool auto_leaf, const std::string &side_token) {
    auto try_build_from_xml = [&](const std::string &xml,
                                  const std::string &src_desc) -> std::unique_ptr<Dynamics> {
      auto dyn = std::make_unique<Dynamics>("", root_link, leaf_link);
      if (dyn->InitFromXml(xml)) {
        RCLCPP_INFO(get_logger(), "KDL 动力学已从 %s 初始化: '%s' -> '%s' (%zu DOF)",
                    src_desc.c_str(), root_link.c_str(), leaf_link.c_str(), dyn->NumJoints());
        return dyn;
      }
      if (auto_leaf && has_gripper_) {
        const std::string fallback_leaf = "openarmx_" + side_token + "_link7";
        RCLCPP_WARN(get_logger(),
                    "URDF 中未找到末端 '%s'，自动回退到 '%s'",
                    leaf_link.c_str(), fallback_leaf.c_str());
        auto fallback = std::make_unique<Dynamics>("", root_link, fallback_leaf);
        if (fallback->InitFromXml(xml)) {
          RCLCPP_INFO(get_logger(), "KDL 动力学回退初始化成功: '%s' -> '%s' (%zu DOF)",
                      root_link.c_str(), fallback_leaf.c_str(), fallback->NumJoints());
          return fallback;
        }
      }
      return nullptr;
    };

    if (!urdf_path.empty()) {
      auto dyn = std::make_unique<Dynamics>(urdf_path, root_link, leaf_link);
      if (!dyn->Init()) {
        if (auto_leaf && has_gripper_) {
          const std::string fallback_leaf = "openarmx_" + side_token + "_link7";
          RCLCPP_WARN(get_logger(),
                      "URDF 文件 '%s' 中未找到末端 '%s'，尝试回退到 '%s'",
                      urdf_path.c_str(), leaf_link.c_str(), fallback_leaf.c_str());
          dyn = std::make_unique<Dynamics>(urdf_path, root_link, fallback_leaf);
          if (!dyn->Init()) {
            throw std::runtime_error("failed to init dynamics from file: " + urdf_path);
          }
        } else {
          throw std::runtime_error("failed to init dynamics from file: " + urdf_path);
        }
      }
      RCLCPP_INFO(get_logger(), "KDL 动力学已从文件 %s 初始化: '%s' -> '%s' (%zu DOF)",
                  urdf_path.c_str(), dyn->StartLink().c_str(), dyn->EndLink().c_str(),
                  dyn->NumJoints());
      arm_dyn_ = std::move(dyn);
    } else if (!urdf_xml_param.empty()) {
      arm_dyn_ = try_build_from_xml(urdf_xml_param, "robot_description 参数");
      if (!arm_dyn_) {
        throw std::runtime_error("failed to init dynamics from robot_description parameter");
      }
    } else {
      RCLCPP_INFO(get_logger(), "未提供 leader_urdf_path / robot_description，正在等待话题 %s (超时 %.1fs)...",
                  urdf_topic.c_str(), wait_timeout_s);
      std::string received_xml;
      auto wait_node = rclcpp::Node::make_shared(
          std::string(this->get_name()) + "_urdf_waiter");
      auto sub = wait_node->create_subscription<std_msgs::msg::String>(
          urdf_topic, rclcpp::QoS(1).transient_local().reliable(),
          [&](const std_msgs::msg::String::SharedPtr msg) {
            if (msg && !msg->data.empty()) {
              received_xml = msg->data;
            }
          });
      rclcpp::executors::SingleThreadedExecutor exec;
      exec.add_node(wait_node);
      const auto deadline = std::chrono::steady_clock::now() +
                            std::chrono::duration<double>(wait_timeout_s);
      while (rclcpp::ok() && received_xml.empty() && std::chrono::steady_clock::now() < deadline) {
        exec.spin_some(50ms);
      }
      if (received_xml.empty()) {
        throw std::runtime_error(
            "Timed out waiting for URDF on topic '" + urdf_topic +
            "'. Please launch follower first or pass leader_urdf_path / robot_description.");
      }
      arm_dyn_ = try_build_from_xml(received_xml, urdf_topic + " 话题");
      if (!arm_dyn_) {
        throw std::runtime_error("failed to init dynamics from topic " + urdf_topic);
      }
    }

    arm_dyn_->SetGravityVector(gx_, gy_, gz_);
    if (verbose_) {
      arm_dyn_->PrintModelSummary();
    }

    bounds_ = ot::extract_joint_bounds_from_urdf_model(arm_dyn_->UrdfModel(), follower_joint_names_);
    if (bounds_.valid) {
      RCLCPP_INFO(get_logger(), "已从 URDF 加载 7 轴关节限位保护");
    } else {
      RCLCPP_WARN(get_logger(), "未能从 URDF 提取全部 7 轴关节限位，将跳过节点侧位置限幅");
    }
  }

  void handle_joint_states(const sensor_msgs::msg::JointState::SharedPtr &msg) {
    if (!msg || msg->name.size() != msg->position.size()) {
      return;
    }
    std::lock_guard<std::mutex> lock(soft_start_mutex_);
    if (soft_start_.has_follower_initial()) {
      return;
    }
    std::unordered_map<std::string, double> pos_map;
    pos_map.reserve(msg->name.size());
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      pos_map[msg->name[i]] = msg->position[i];
    }
    std::array<double, ot::ARM_DOF> q_init{};
    for (std::size_t i = 0; i < ot::ARM_DOF; ++i) {
      auto it = pos_map.find(follower_joint_names_[i]);
      if (it == pos_map.end() || !std::isfinite(it->second)) {
        return;
      }
      q_init[i] = it->second;
    }
    soft_start_.set_follower_initial(q_init);
    RCLCPP_INFO(get_logger(), "已获取从动端初始位姿，启用软启动平滑接管 (%.2fs)",
                soft_start_duration_s_);
  }

  void controlLoop() {
    if (!arm_bus_ || !arm_dyn_) {
      return;
    }

    try {
      // Single CAN poll per control cycle (reused for both gravity comp and follower publishing!)
      arm_bus_->refresh_all();
      arm_bus_->recv_all(can_recv_timeout_us_);

      const auto arm_motors = arm_bus_->get_arm().get_motors();
      const size_t nj_hw = arm_motors.size();
      const size_t nj_kdl = arm_dyn_->NumJoints();
      const size_t nj = std::min(nj_hw, nj_kdl);
      if (nj < ot::ARM_DOF) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                             "关节数不足: hw=%zu, kdl=%zu", nj_hw, nj_kdl);
        return;
      }

      const auto now_steady = std::chrono::steady_clock::now();
      frame_count_++;
      const auto ms_since_last_display =
          std::chrono::duration_cast<std::chrono::milliseconds>(now_steady - last_hz_display_)
              .count();

      bool all_steady = true;
      for (size_t i = 0; i < nj; ++i) {
        const double s = (i < dir_signs_.size()) ? dir_signs_[i] : 1.0;
        const double offs = (i < joint_offsets_.size()) ? joint_offsets_[i] : 0.0;
        tau_meas_[i] = s * arm_motors[i]->get_torque();
        q_[i] = s * arm_motors[i]->get_position() + offs;
        qd_[i] = s * arm_motors[i]->get_velocity();
        if (std::fabs(qd_[i]) > vel_hold_thresh_) {
          all_steady = false;
        }
      }

      if (!all_steady) {
        last_unsteady_time_ = now_steady;
        hold_latched_ = false;
      } else {
        const auto ms_since =
            std::chrono::duration_cast<std::chrono::milliseconds>(now_steady - last_unsteady_time_)
                .count();
        if (ms_since >= hold_settle_ms_ && !hold_latched_) {
          for (size_t i = 0; i < nj; ++i) {
            hold_target_[i] = q_[i];
          }
          hold_latched_ = true;
        }
      }

      arm_dyn_->GetGravity(q_.data(), tau_g_.data());

      double max_abs_tau = 0.0;
      for (size_t i = 0; i < nj; ++i) {
        tau_g_[i] *= g_scale_;
        tau_damp_[i] = -kd_damp_ * qd_[i];
        tau_hold_[i] = hold_latched_ ? (kp_hold_ * (hold_target_[i] - q_[i])) : 0.0;
        max_abs_tau = std::max(max_abs_tau, std::fabs(tau_g_[i] + tau_damp_[i] + tau_hold_[i]));
      }

      std::vector<openarmx::oribot_motor::MotionControlParam> cmds;
      cmds.reserve(nj);
      for (size_t i = 0; i < nj; ++i) {
        const double tau_joint = tau_g_[i] + tau_damp_[i] + tau_hold_[i];
        const double s = (i < dir_signs_.size()) ? dir_signs_[i] : 1.0;
        const double limit =
            (i < tau_limits_.size()) ? tau_limits_[i] : std::numeric_limits<double>::infinity();

        double tau_motor = s * tau_joint;
        if (std::isfinite(limit) && std::fabs(tau_motor) > limit) {
          tau_motor = (tau_motor >= 0.0) ? limit : -limit;
        }

        openarmx::oribot_motor::MotionControlParam p{};
        p.position = 0.0;
        p.velocity = 0.0;
        p.kp = 0.0;
        p.kd = 0.0;
        p.torque = tau_motor;
        cmds.push_back(p);
      }

      arm_bus_->get_arm().send_motion_control_commands(cmds);

      // Publish follower command using the exact same fresh sample
      publishFollowerCommandFromSample();

      // Fixed 1Hz telemetry logging (always resets last_hz_display_)
      if (ms_since_last_display >= 1000) {
        const auto total_ms =
            std::chrono::duration_cast<std::chrono::milliseconds>(now_steady - start_time_).count();
        const double hz =
            (frame_count_ * 1000.0) / std::max(1.0, static_cast<double>(total_ms));
        RCLCPP_INFO(get_logger(),
                    "[%s] Loop=%.1f Hz, |tau|_max=%.2f Nm, hold=%s",
                    arm_side_.c_str(), hz, max_abs_tau, hold_latched_ ? "yes" : "no");

        if (verbose_) {
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(3);
          for (size_t i = 0; i < nj; ++i) {
            const double tau_cmd = tau_g_[i] + tau_damp_[i] + tau_hold_[i];
            oss << "\n    j" << i << ": q=" << q_[i] << ", qd=" << qd_[i]
                << ", g=" << tau_g_[i] << ", d=" << tau_damp_[i] << ", h=" << tau_hold_[i]
                << ", cmd=" << tau_cmd << ", meas=" << tau_meas_[i];
          }
          RCLCPP_INFO(get_logger(), "%s", oss.str().c_str());
        }
        last_hz_display_ = now_steady;
      }
    } catch (const std::exception &e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "controlLoop 异常: %s", e.what());
    }
  }

  void publishFollowerCommandFromSample() {
    const rclcpp::Time now = this->now();
    const double now_s = now.seconds();

    if (soft_start_enable_ && !soft_start_wait_done_) {
      bool ready = false;
      {
        std::lock_guard<std::mutex> lock(soft_start_mutex_);
        ready = soft_start_.has_follower_initial();
      }
      if (ready) {
        soft_start_wait_done_ = true;
      } else if ((now - ros_startup_time_).seconds() < soft_start_wait_js_s_) {
        return;
      } else {
        soft_start_wait_done_ = true;
        RCLCPP_WARN(get_logger(),
                    "等待 /joint_states 超时 (%.2fs)，将直接向从动端发布",
                    soft_start_wait_js_s_);
      }
    }

    std::array<double, ot::ARM_DOF> q_leader{};
    std::array<double, ot::ARM_DOF> dq_leader{};
    for (std::size_t i = 0; i < ot::ARM_DOF; ++i) {
      q_leader[i] = q_[i];
      dq_leader[i] = qd_[i];
    }

    std::array<double, ot::ARM_DOF> q_out{};
    std::array<double, ot::ARM_DOF> dq_out{};
    {
      std::lock_guard<std::mutex> lock(soft_start_mutex_);
      soft_start_.apply(now_s, q_leader, dq_leader, q_out, dq_out);
    }

    if (arm_command_mode_ == ot::ArmCommandMode::JOINT_REFERENCE && follower_ref_pub_) {
      ++sequence_;
      const auto msg = ot::make_joint_reference_msg(
          follower_joint_names_, now, sequence_, command_timeout_s_, q_out, dq_out, bounds_,
          max_velocity_, vel_ff_scale_);
      follower_ref_pub_->publish(msg);
    } else if (follower_cmd_pub_) {
      follower_cmd_pub_->publish(ot::make_arm_commands_msg(q_out, bounds_));
    }

    if (has_gripper_ && follower_gripper_pub_) {
      const auto gripper_motors = arm_bus_->get_gripper().get_motors();
      if (!gripper_motors.empty()) {
        const double gripper_m = ot::motor_radians_to_gripper_m(
            gripper_motors[0]->get_position(), invert_gripper_, gripper_min_m_, gripper_max_m_);
        follower_gripper_pub_->publish(ot::make_gripper_command_msg(gripper_m));
      }
    }
  }

  // Node configuration
  std::string arm_side_;
  std::string follower_prefix_;
  std::array<std::string, ot::ARM_DOF> follower_joint_names_;
  bool can_fd_ = false;
  int can_recv_timeout_us_ = 1500;
  bool has_gripper_ = true;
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
  std::mutex soft_start_mutex_;
  ot::TeleopSoftStart soft_start_{true, 1.5};

  std::unique_ptr<openarmx::can::socket::OpenArmX> arm_bus_;
  std::unique_ptr<Dynamics> arm_dyn_;
  ot::JointBounds bounds_;

  std::vector<double> tau_limits_;
  std::vector<double> dir_signs_;
  std::vector<double> joint_offsets_;

  double g_scale_ = 0.9;
  double kd_damp_ = 0.0;
  double kp_hold_ = 0.0;
  double vel_hold_thresh_ = 0.02;
  bool verbose_ = false;
  int hold_settle_ms_ = 300;
  double gx_ = 0.0, gy_ = -9.81, gz_ = 0.0;

  std::vector<double> q_;
  std::vector<double> qd_;
  std::vector<double> tau_g_;
  std::vector<double> tau_damp_;
  std::vector<double> tau_hold_;
  std::vector<double> tau_meas_;
  std::vector<double> hold_target_;
  bool hold_latched_ = false;

  std::chrono::steady_clock::time_point last_unsteady_time_{};
  std::chrono::steady_clock::time_point start_time_{};
  std::chrono::steady_clock::time_point last_hz_display_{};
  rclcpp::Time ros_startup_time_;
  int frame_count_ = 0;
  uint64_t sequence_ = 0;

  rclcpp::Publisher<openarmx_interfaces::msg::JointReference7>::SharedPtr follower_ref_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr follower_cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr follower_gripper_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<TeleopLeaderWithGravitySingle>();
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_ERROR(rclcpp::get_logger("teleop_bimanual_with_gravity_single"), "致命错误: %s",
                 e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
