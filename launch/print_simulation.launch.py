"""
print_simulation.launch.py
==========================
Launch file để mô phỏng quá trình in trong RViz.

Khởi động:
  1. Doosan A0509 emulator (mode=virtual)
  2. robot_state_publisher (URDF → TF)
  3. joint_state_broadcaster + controller
  4. visualization_node (toolpath markers)
  5. RViz2 (với config đã cài sẵn)

Cách chạy:
  # Build trước
  cd ~/ros2_ws && colcon build --symlink-install
  source install/setup.bash

  # Chạy simulation với Cura G-code
  ros2 launch rb_6axis_printer3d print_simulation.launch.py \\
      gcode_file:=/home/sonnguyen/RB_6axis_printer3D/CFFFP_Tru.gcode

  # Chạy với enhanced G-code sau postprocessor
  ros2 launch rb_6axis_printer3d print_simulation.launch.py \\
      gcode_file:=/home/sonnguyen/RB_6axis_printer3D/gcode_samples/enhanced.gcode \\
      playback_speed:=20.0
"""

import os
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    # ── Launch Arguments ─────────────────────────────────────────
    args = [
        DeclareLaunchArgument(
            'gcode_file',
            default_value='',
            description='Đường dẫn đến G-code file (Cura hoặc Enhanced)'
        ),
        DeclareLaunchArgument(
            'playback_speed',
            default_value='10.0',
            description='Tốc độ phát lại (bội số, 1.0=thật, 10.0=nhanh x10)'
        ),
        DeclareLaunchArgument(
            'model',
            default_value='a0509',
            description='Doosan robot model'
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='virtual',
            description='virtual = emulator, real = robot thật'
        ),
        DeclareLaunchArgument(
            'host',
            default_value='127.0.0.1',
            description='Robot IP (dùng 127.0.0.1 cho emulator)'
        ),
        DeclareLaunchArgument(
            'port',
            default_value='12345',
            description='Robot port'
        ),
    ]

    # ── 1. Include Doosan Bringup (emulator + URDF + controllers) ──
    doosan_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('dsr_bringup2'),
                'launch',
                'dsr_bringup2_rviz.launch.py'
            ])
        ]),
        launch_arguments={
            'name':  'dsr01',
            'model': LaunchConfiguration('model'),
            'mode':  LaunchConfiguration('mode'),
            'host':  LaunchConfiguration('host'),
            'port':  LaunchConfiguration('port'),
            'color': 'white',
        }.items()
    )

    # ── 2. Gcode Executor (chạy sau 25s để chờ emulator sẵn sàng) ──
    gcode_executor_node = TimerAction(
        period=25.0,
        actions=[
            Node(
                package='rb_6axis_printer3d',
                executable='gcode_executor',
                name='gcode_executor',
                output='screen',
                parameters=[{
                    'gcode_file':        LaunchConfiguration('gcode_file'),
                    'dry_run':           True,
                    'robot_speed_factor': LaunchConfiguration('playback_speed'),
                }]
            )
        ]
    )

    return LaunchDescription(args + [
        doosan_bringup,
        gcode_executor_node,
    ])
