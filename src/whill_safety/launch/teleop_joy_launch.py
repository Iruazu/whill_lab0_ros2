"""ゲームパッド teleop（Issue #214）: joy_node + teleop_twist_joy.

配車 Web（whill_dispatch）を起動せずに /cmd_vel_teleop を出す入口。
m6r_bringup_launch.py から `joy:=true` で読み込む。単独でも起動できる:

    ros2 launch whill_safety teleop_joy_launch.py

L1 を押している間だけ /cmd_vel_teleop を 20 Hz で出す。離すとゼロを 1 回
出して止まり、twist_mux の teleop 枠（timeout 0.5 s）が空く。

dispatch_node も /cmd_vel_teleop に出す。配車 Web の手動救出と同時に
操作しない（両方が同じ枠に書き、後着が勝つ）。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('whill_safety'),
        'config', 'teleop_joy_ps5.yaml')
    config = LaunchConfiguration('joy_config')

    return LaunchDescription([
        DeclareLaunchArgument(
            'joy_config',
            default_value=default_config,
            description='joy_node と teleop_twist_joy_node のパラメータ。'
                        '既定は PS5（L1 で有効、最高 0.45 m/s）。'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='実機では false のまま。'),
        Node(
            package='joy', executable='joy_node', name='joy_node',
            parameters=[config,
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen'),
        Node(
            package='teleop_twist_joy', executable='teleop_node',
            name='teleop_twist_joy_node',
            parameters=[config,
                        {'use_sim_time': LaunchConfiguration('use_sim_time')}],
            # 上流の出力 /cmd_vel を twist_mux の teleop 枠へ。/cmd_vel へ直接
            # 出すと twist_mux と failsafe を素通りするため、必ず付け替える。
            remappings=[('/cmd_vel', '/cmd_vel_teleop')],
            output='screen'),
    ])
