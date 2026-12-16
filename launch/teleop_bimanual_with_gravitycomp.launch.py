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
OpenArmX 带重力补偿的主从遥操作启动文件（支持双臂 / 单右臂 / 单左臂）
默认自动通过 xacro 渲染 openarmx_integrated_description，无需手动生成 /tmp/v10_bimanual.urdf。
"""

import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ('1', 'true', 'yes', 'on')


def _render_default_urdf(has_gripper: bool) -> str:
    desc_share = get_package_share_directory('openarmx_integrated_description')
    xacro_path = os.path.join(desc_share, 'urdf', 'robot', 'openarmx.urdf.xacro')
    cmd = [
        'xacro',
        xacro_path,
        'bimanual:=true',
        f'hand:={"true" if has_gripper else "false"}',
        'ros2_control:=false',
    ]
    res = subprocess.run(cmd, check=True, capture_output=True, text=True)
    return res.stdout


def _launch_setup(context, *args, **kwargs):
    def val(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    mode = val('mode').strip()
    can_fd = _as_bool(val('can_fd'))
    has_gripper = _as_bool(val('has_gripper'))
    invert_gripper = _as_bool(val('invert_gripper'))
    use_topic_urdf = _as_bool(val('use_robot_description_topic'))
    urdf_path = val('leader_urdf_path').strip()

    robot_description_xml = ''
    if not urdf_path and not use_topic_urdf:
        robot_description_xml = _render_default_urdf(has_gripper=has_gripper)

    common_params = {
        'can_fd': can_fd,
        'can_recv_timeout_us': int(val('can_recv_timeout_us')),
        'has_gripper': has_gripper,
        'invert_gripper': invert_gripper,
        'leader_urdf_path': urdf_path,
        'robot_description': robot_description_xml,
        'robot_description_topic': val('robot_description_topic'),
        'follower_arm_controller_suffix': val('follower_arm_controller_suffix'),
        'follower_gripper_controller_suffix': val('follower_gripper_controller_suffix'),
        'arm_command_mode': val('arm_command_mode'),
        'velocity_feedforward_scale': float(val('velocity_feedforward_scale')),
        'command_timeout_s': float(val('command_timeout_s')),
        'control_rate_hz': int(val('control_rate_hz')),
        'soft_start_enable': _as_bool(val('soft_start_enable')),
        'soft_start_duration_s': float(val('soft_start_duration_s')),
        'kd_damp': float(val('kd_damp')),
        'kp_hold': float(val('kp_hold')),
        'vel_hold_thresh': float(val('vel_hold_thresh')),
        'hold_settle_ms': int(val('hold_settle_ms')),
        'verbose': _as_bool(val('verbose')),
    }

    nodes = []
    if mode in ('bimanual', 'right_only'):
        right_params = dict(common_params)
        right_params.update({
            'arm_side': 'right_arm',
            'leader_can': val('leader_right_can'),
            'follower_prefix': val('follower_right_prefix'),
            'g_scale': float(val('right_g_scale')),
            'gdir': [0.0, -9.81, 0.0],
        })
        nodes.append(
            Node(
                package='openarmx_teleop_bimanual',
                executable='teleop_bimanual_with_gravitycomp_single',
                name='teleop_bimanual_with_gravitycomp_right',
                output='screen',
                parameters=[right_params],
            )
        )

    if mode in ('bimanual', 'left_only'):
        left_params = dict(common_params)
        left_params.update({
            'arm_side': 'left_arm',
            'leader_can': val('leader_left_can'),
            'follower_prefix': val('follower_left_prefix'),
            'g_scale': float(val('left_g_scale')),
            'gdir': [0.0, 9.81, 0.0],
        })
        nodes.append(
            Node(
                package='openarmx_teleop_bimanual',
                executable='teleop_bimanual_with_gravitycomp_single',
                name='teleop_bimanual_with_gravitycomp_left',
                output='screen',
                parameters=[left_params],
            )
        )

    return nodes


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
            description='主动端右臂 CAN 接口 (默认: can0)',
        ),
        DeclareLaunchArgument(
            'leader_left_can',
            default_value='can1',
            description='主动端左臂 CAN 接口 (默认: can1)',
        ),
        DeclareLaunchArgument(
            'can_fd',
            default_value='false',
            description='主动端是否启用 CAN FD (默认: false)',
        ),
        DeclareLaunchArgument(
            'can_recv_timeout_us',
            default_value='1500',
            description='单次 CAN 接收超时 (us, 默认: 1500)',
        ),
        DeclareLaunchArgument(
            'has_gripper',
            default_value='true',
            description='主从臂是否安装夹爪 (默认: true；为 true 时 KDL 链自动包含 openarmx_*_hand 夹爪重力)',
        ),
        DeclareLaunchArgument(
            'invert_gripper',
            default_value='false',
            description='是否反转夹爪方向 (默认: false)',
        ),
        DeclareLaunchArgument(
            'leader_urdf_path',
            default_value='',
            description='自定义 URDF 文件路径 (留空则自动渲染 openarmx_integrated_description)',
        ),
        DeclareLaunchArgument(
            'use_robot_description_topic',
            default_value='false',
            description='为 true 且 leader_urdf_path 为空时，直接订阅 /robot_description 话题 (默认: false)',
        ),
        DeclareLaunchArgument(
            'robot_description_topic',
            default_value='/robot_description',
            description='URDF 话题名 (默认: /robot_description)',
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
            'soft_start_enable',
            default_value='true',
            description='是否启用启动软过渡 (默认: true)',
        ),
        DeclareLaunchArgument(
            'soft_start_duration_s',
            default_value='1.5',
            description='启动软过渡时长 (s, 默认: 1.5)',
        ),
        DeclareLaunchArgument(
            'right_g_scale',
            default_value='0.9',
            description='右臂重力补偿缩放系数 (默认: 0.9)',
        ),
        DeclareLaunchArgument(
            'left_g_scale',
            default_value='0.8',
            description='左臂重力补偿缩放系数 (默认: 0.8)',
        ),
        DeclareLaunchArgument(
            'kd_damp',
            default_value='0.0',
            description='主动阻尼系数 (默认: 0.0)',
        ),
        DeclareLaunchArgument(
            'kp_hold',
            default_value='0.0',
            description='静止位置保持刚度 (默认: 0.0)',
        ),
        DeclareLaunchArgument(
            'vel_hold_thresh',
            default_value='0.02',
            description='触发位置保持的速度阈值 (rad/s, 默认: 0.02)',
        ),
        DeclareLaunchArgument(
            'hold_settle_ms',
            default_value='300',
            description='触发位置保持的静止判定时长 (ms, 默认: 300)',
        ),
        DeclareLaunchArgument(
            'verbose',
            default_value='false',
            description='是否每秒打印各关节详细力矩与状态 (默认: false)',
        ),
    ]

    return LaunchDescription(declared_args + [OpaqueFunction(function=_launch_setup)])
