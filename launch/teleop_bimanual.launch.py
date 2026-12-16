#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
#
# To view a copy of this license, visit:
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

"""
OpenArmX 双臂/单臂遥操作启动文件（无重力补偿）
从主动端 ORIBOT 电机读取关节位置/速度与夹爪状态，发送到从动端模块化控制器（兼容四合一 Mux）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    declared_args = [
        DeclareLaunchArgument(
            'mode',
            default_value='bimanual',
            choices=['bimanual', 'right_only', 'left_only'],
            description='运行模式: bimanual / right_only / left_only (默认: bimanual)',
        ),
        DeclareLaunchArgument(
            'leader_right_can',
            default_value='can0',
            description='主动端右臂 CAN 接口 (默认: can0，注意与从动端区分)',
        ),
        DeclareLaunchArgument(
            'leader_left_can',
            default_value='can1',
            description='主动端左臂 CAN 接口 (默认: can1，注意与从动端区分)',
        ),
        DeclareLaunchArgument(
            'can_fd',
            default_value='false',
            description='主动端是否启用 CAN FD (默认: false)',
        ),
        DeclareLaunchArgument(
            'has_gripper',
            default_value='true',
            description='主动端与从动端是否带夹爪 (默认: true)',
        ),
        DeclareLaunchArgument(
            'invert_joints',
            default_value='true',
            description='是否反转主动端 7 个关节方向以匹配硬件定义 (默认: true)',
        ),
        DeclareLaunchArgument(
            'invert_gripper',
            default_value='false',
            description='是否反转夹爪方向 (默认: false)',
        ),
        DeclareLaunchArgument(
            'follower_right_prefix',
            default_value='right',
            description='从动端右臂前缀 (默认: right)',
        ),
        DeclareLaunchArgument(
            'follower_left_prefix',
            default_value='left',
            description='从动端左臂前缀 (默认: left)',
        ),
        DeclareLaunchArgument(
            'follower_arm_controller_suffix',
            default_value='forward_position_controller',
            description='从动端臂控制器后缀 (默认: forward_position_controller)',
        ),
        DeclareLaunchArgument(
            'follower_gripper_controller_suffix',
            default_value='gripper_forward_position_controller',
            description='从动端夹爪控制器后缀 (模块化默认: gripper_forward_position_controller；v2 旧入口可改为 gripper_controller)',
        ),
        DeclareLaunchArgument(
            'arm_command_mode',
            default_value='joint_reference',
            choices=['joint_reference', 'commands'],
            description='从动端 7 轴臂指令协议: joint_reference(带速度前馈, 默认) 或 commands(纯 7 维位置)',
        ),
        DeclareLaunchArgument(
            'velocity_feedforward_scale',
            default_value='1.0',
            description='JointReference7 速度前馈缩放系数 (默认: 1.0)',
        ),
        DeclareLaunchArgument(
            'command_timeout_s',
            default_value='0.1',
            description='JointReference7 有效超时时间 (s, 默认: 0.1)',
        ),
        DeclareLaunchArgument(
            'control_rate_hz',
            default_value='100',
            description='控制循环频率 (Hz, 默认: 100)',
        ),
        DeclareLaunchArgument(
            'can_recv_timeout_us',
            default_value='1500',
            description='单次 CAN 接收超时 (us, 默认: 1500)',
        ),
        DeclareLaunchArgument(
            'soft_start_enable',
            default_value='true',
            description='是否启用启动软过渡，防止主从初始姿态差导致突变 (默认: true)',
        ),
        DeclareLaunchArgument(
            'soft_start_duration_s',
            default_value='1.5',
            description='启动软过渡时长 (s, 默认: 1.5)',
        ),
        DeclareLaunchArgument(
            'robot_description_topic',
            default_value='/robot_description',
            description='用于自动获取从动端关节限位的 URDF 话题 (默认: /robot_description)',
        ),
    ]

    teleop_node = Node(
        package='openarmx_teleop_bimanual',
        executable='teleop_bimanual_node',
        name='teleop_bimanual_node',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'leader_right_can': LaunchConfiguration('leader_right_can'),
            'leader_left_can': LaunchConfiguration('leader_left_can'),
            'can_fd': ParameterValue(LaunchConfiguration('can_fd'), value_type=bool),
            'has_gripper': ParameterValue(LaunchConfiguration('has_gripper'), value_type=bool),
            'invert_joints': ParameterValue(LaunchConfiguration('invert_joints'), value_type=bool),
            'invert_gripper': ParameterValue(LaunchConfiguration('invert_gripper'), value_type=bool),
            'follower_right_prefix': LaunchConfiguration('follower_right_prefix'),
            'follower_left_prefix': LaunchConfiguration('follower_left_prefix'),
            'follower_arm_controller_suffix': LaunchConfiguration('follower_arm_controller_suffix'),
            'follower_gripper_controller_suffix': LaunchConfiguration('follower_gripper_controller_suffix'),
            'arm_command_mode': LaunchConfiguration('arm_command_mode'),
            'velocity_feedforward_scale': ParameterValue(
                LaunchConfiguration('velocity_feedforward_scale'), value_type=float
            ),
            'command_timeout_s': ParameterValue(
                LaunchConfiguration('command_timeout_s'), value_type=float
            ),
            'control_rate_hz': ParameterValue(
                LaunchConfiguration('control_rate_hz'), value_type=int
            ),
            'can_recv_timeout_us': ParameterValue(
                LaunchConfiguration('can_recv_timeout_us'), value_type=int
            ),
            'soft_start_enable': ParameterValue(
                LaunchConfiguration('soft_start_enable'), value_type=bool
            ),
            'soft_start_duration_s': ParameterValue(
                LaunchConfiguration('soft_start_duration_s'), value_type=float
            ),
            'robot_description_topic': LaunchConfiguration('robot_description_topic'),
        }],
    )

    return LaunchDescription(declared_args + [teleop_node])
