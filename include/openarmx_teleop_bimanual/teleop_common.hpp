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

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <openarmx/oribot_motor/oribot_motor_constants.hpp>
#include <openarmx_interfaces/msg/joint_reference7.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <urdf_parser/urdf_parser.h>

namespace openarmx_teleop {

constexpr std::size_t ARM_DOF = 7;

// Gripper kinematics conversion matching openarmx_hardware::GripperHardware
constexpr double GRIPPER_MAX_OPEN_M = 0.044;
constexpr double GRIPPER_MOTOR_MAX_RAD = 1.0472;  // 60 deg

// Default per-joint velocity bounds matching openarmx_bringup controller YAML
inline constexpr std::array<double, ARM_DOF> DEFAULT_MAX_VELOCITY = {
    4.5, 4.5, 6.0, 6.0, 9.9, 9.9, 9.9};

inline std::vector<openarmx::oribot_motor::MotorType> default_arm_motor_types() {
  using openarmx::oribot_motor::MotorType;
  return {
      MotorType::OB04,  // Joint 1
      MotorType::OB04,  // Joint 2
      MotorType::OB03,  // Joint 3
      MotorType::OB03,  // Joint 4
      MotorType::OB00,  // Joint 5
      MotorType::OB00,  // Joint 6
      MotorType::OB00,  // Joint 7
  };
}

inline std::vector<uint32_t> default_arm_motor_ids() {
  return {0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07};
}

constexpr uint32_t DEFAULT_GRIPPER_MOTOR_ID = 0x08;
constexpr openarmx::oribot_motor::MotorType DEFAULT_GRIPPER_MOTOR_TYPE =
    openarmx::oribot_motor::MotorType::OB00;

enum class ArmCommandMode {
  JOINT_REFERENCE,  // openarmx_interfaces/msg/JointReference7 -> ~/joint_reference
  COMMANDS,         // std_msgs/msg/Float64MultiArray (7-DOF)  -> ~/commands
};

inline bool parse_arm_command_mode(const std::string &mode_str, ArmCommandMode &out) {
  if (mode_str == "joint_reference") {
    out = ArmCommandMode::JOINT_REFERENCE;
    return true;
  }
  if (mode_str == "commands") {
    out = ArmCommandMode::COMMANDS;
    return true;
  }
  return false;
}

inline std::string normalize_prefix(const std::string &prefix) {
  std::string out = prefix;
  while (!out.empty() && out.back() == '_') {
    out.pop_back();
  }
  return out;
}

inline std::array<std::string, ARM_DOF> build_arm_joint_names(const std::string &follower_prefix) {
  const std::string p = normalize_prefix(follower_prefix);
  const std::string base = p.empty() ? "openarmx_joint" : ("openarmx_" + p + "_joint");
  std::array<std::string, ARM_DOF> names;
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    names[i] = base + std::to_string(i + 1);
  }
  return names;
}

inline std::string build_controller_topic(const std::string &follower_prefix,
                                          const std::string &controller_suffix,
                                          const std::string &subtopic) {
  const std::string p = normalize_prefix(follower_prefix);
  std::string ctrl = controller_suffix;
  while (!ctrl.empty() && ctrl.front() == '/') {
    ctrl.erase(ctrl.begin());
  }
  std::string sub = subtopic;
  while (!sub.empty() && sub.front() == '/') {
    sub.erase(sub.begin());
  }
  if (p.empty()) {
    return "/" + ctrl + "/" + sub;
  }
  return "/" + p + "_" + ctrl + "/" + sub;
}

inline double motor_radians_to_gripper_m(double motor_rad, bool invert_gripper,
                                         double min_m = 0.0,
                                         double max_m = GRIPPER_MAX_OPEN_M) {
  if (!std::isfinite(motor_rad)) {
    return min_m;
  }
  const double signed_rad = invert_gripper ? -motor_rad : motor_rad;
  const double joint_m = GRIPPER_MAX_OPEN_M * (signed_rad / GRIPPER_MOTOR_MAX_RAD);
  return std::clamp(joint_m, min_m, max_m);
}

struct JointBounds {
  std::array<double, ARM_DOF> lower{};
  std::array<double, ARM_DOF> upper{};
  bool valid = false;
};

inline JointBounds extract_joint_bounds_from_urdf_model(
    const std::shared_ptr<urdf::ModelInterface> &model,
    const std::array<std::string, ARM_DOF> &joint_names) {
  JointBounds bounds;
  if (!model) {
    return bounds;
  }
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    const auto joint = model->getJoint(joint_names[i]);
    if (!joint || !joint->limits || !std::isfinite(joint->limits->lower) ||
        !std::isfinite(joint->limits->upper) || joint->limits->lower > joint->limits->upper) {
      return JointBounds{};
    }
    bounds.lower[i] = joint->limits->lower;
    bounds.upper[i] = joint->limits->upper;
  }
  bounds.valid = true;
  return bounds;
}

inline JointBounds extract_joint_bounds_from_urdf_xml(
    const std::string &urdf_xml,
    const std::array<std::string, ARM_DOF> &joint_names) {
  if (urdf_xml.empty()) {
    return JointBounds{};
  }
  const auto model = urdf::parseURDF(urdf_xml);
  return extract_joint_bounds_from_urdf_model(model, joint_names);
}

inline std::array<double, ARM_DOF> clamp_positions(
    const std::array<double, ARM_DOF> &q, const JointBounds &bounds) {
  std::array<double, ARM_DOF> out = q;
  if (!bounds.valid) {
    return out;
  }
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    out[i] = std::clamp(out[i], bounds.lower[i], bounds.upper[i]);
  }
  return out;
}

inline std::array<double, ARM_DOF> clamp_velocities(
    const std::array<double, ARM_DOF> &dq,
    const std::array<double, ARM_DOF> &vmax,
    double scale) {
  std::array<double, ARM_DOF> out{};
  for (std::size_t i = 0; i < ARM_DOF; ++i) {
    const double scaled = std::isfinite(dq[i]) ? (dq[i] * scale) : 0.0;
    const double lim = (std::isfinite(vmax[i]) && vmax[i] > 0.0) ? vmax[i] : 0.0;
    out[i] = (lim > 0.0) ? std::clamp(scaled, -lim, lim) : 0.0;
  }
  return out;
}

// Smoothly blends the first published arm commands from the follower's initial
// measured joint state to the leader's position so startup never causes a sudden snap.
class TeleopSoftStart {
public:
  TeleopSoftStart(bool enabled, double duration_s, double align_tolerance_rad = 0.05)
      : enabled_(enabled),
        duration_s_(std::max(0.0, duration_s)),
        align_tolerance_rad_(std::max(0.0, align_tolerance_rad)) {}

  void set_follower_initial(const std::array<double, ARM_DOF> &q_follower) {
    if (!has_follower_init_) {
      q_follower_init_ = q_follower;
      has_follower_init_ = true;
    }
  }

  bool has_follower_initial() const { return has_follower_init_; }
  bool is_blending() const { return blending_; }
  bool is_finished() const { return finished_; }

  void apply(double now_s,
             const std::array<double, ARM_DOF> &q_leader,
             const std::array<double, ARM_DOF> &dq_leader,
             std::array<double, ARM_DOF> &q_out,
             std::array<double, ARM_DOF> &dq_out) {
    if (!enabled_ || duration_s_ <= 0.0 || finished_ || !has_follower_init_) {
      q_out = q_leader;
      dq_out = dq_leader;
      finished_ = true;
      blending_ = false;
      return;
    }

    if (!started_) {
      started_ = true;
      start_time_s_ = now_s;
      double max_err = 0.0;
      for (std::size_t i = 0; i < ARM_DOF; ++i) {
        max_err = std::max(max_err, std::fabs(q_leader[i] - q_follower_init_[i]));
      }
      if (max_err <= align_tolerance_rad_) {
        q_out = q_leader;
        dq_out = dq_leader;
        finished_ = true;
        blending_ = false;
        return;
      }
      blending_ = true;
    }

    const double elapsed = std::max(0.0, now_s - start_time_s_);
    const double u = std::clamp(elapsed / duration_s_, 0.0, 1.0);
    // Smoothstep S-curve: s(0)=0, s(1)=1, s'(0)=s'(1)=0
    const double alpha = u * u * (3.0 - 2.0 * u);
    const double dalpha_dt = (u < 1.0) ? (6.0 * u * (1.0 - u) / duration_s_) : 0.0;

    for (std::size_t i = 0; i < ARM_DOF; ++i) {
      const double diff = q_leader[i] - q_follower_init_[i];
      q_out[i] = q_follower_init_[i] + alpha * diff;
      dq_out[i] = alpha * dq_leader[i] + dalpha_dt * diff;
    }

    if (u >= 1.0) {
      finished_ = true;
      blending_ = false;
    }
  }

private:
  bool enabled_ = true;
  double duration_s_ = 1.5;
  double align_tolerance_rad_ = 0.05;
  bool has_follower_init_ = false;
  bool started_ = false;
  bool blending_ = false;
  bool finished_ = false;
  double start_time_s_ = 0.0;
  std::array<double, ARM_DOF> q_follower_init_{};
};

inline openarmx_interfaces::msg::JointReference7 make_joint_reference_msg(
    const std::array<std::string, ARM_DOF> &joint_names,
    const builtin_interfaces::msg::Time &source_stamp,
    uint64_t sequence,
    double validity_timeout_s,
    const std::array<double, ARM_DOF> &q_in,
    const std::array<double, ARM_DOF> &dq_in,
    const JointBounds &bounds,
    const std::array<double, ARM_DOF> &vmax,
    double vel_ff_scale) {
  openarmx_interfaces::msg::JointReference7 msg;
  msg.joint_names = joint_names;
  msg.source_stamp = source_stamp;
  msg.sequence = sequence;
  msg.active = true;
  msg.validity_timeout_s = validity_timeout_s;
  msg.position = clamp_positions(q_in, bounds);
  msg.velocity = clamp_velocities(dq_in, vmax, vel_ff_scale);
  msg.acceleration.fill(0.0);
  return msg;
}

inline std_msgs::msg::Float64MultiArray make_arm_commands_msg(
    const std::array<double, ARM_DOF> &q_in, const JointBounds &bounds) {
  std_msgs::msg::Float64MultiArray msg;
  const auto clamped = clamp_positions(q_in, bounds);
  msg.data.assign(clamped.begin(), clamped.end());
  return msg;
}

inline std_msgs::msg::Float64MultiArray make_gripper_command_msg(double gripper_m) {
  std_msgs::msg::Float64MultiArray msg;
  msg.data = {gripper_m};
  return msg;
}

}  // namespace openarmx_teleop
