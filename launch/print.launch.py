"""
print.launch.py
===============
Launch file để khởi động toàn bộ hệ thống in.

Cách chạy:
  ros2 launch rb_6axis_printer3d print.launch.py \
    gcode_file:=/path/to/enhanced.gcode \
    dry_run:=false

Để test an toàn (không chạy robot thật):
  ros2 launch rb_6axis_printer3d print.launch.py dry_run:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ===== Khai báo launch arguments =====
    gcode_file_arg = DeclareLaunchArgument(
        'gcode_file',
        default_value='',
        description='Đường dẫn đến enhanced G-code file'
    )

    dry_run_arg = DeclareLaunchArgument(
        'dry_run',
        default_value='false',
        description='Nếu true: chạy thử (không extrude thật)'
    )

    robot_speed_factor_arg = DeclareLaunchArgument(
        'robot_speed_factor',
        default_value='0.3',
        description='Tốc độ robot (0.0-1.0), mặc định 30% để an toàn'
    )

    # ===== Node: GcodeExecutor =====
    gcode_executor_node = Node(
        package='rb_6axis_printer3d',
        executable='gcode_executor',
        name='gcode_executor',
        output='screen',
        parameters=[{
            'gcode_file': LaunchConfiguration('gcode_file'),
            'dry_run': LaunchConfiguration('dry_run'),
            'robot_speed_factor': LaunchConfiguration('robot_speed_factor'),
            # Config files — được install vào share/ khi colcon build
            'robot_config': '/home/sonnguyen/RB_6axis_printer3D/config/robot_config.yaml',
            'printer_config': '/home/sonnguyen/RB_6axis_printer3D/config/printer_config.yaml',
        }]
    )

    # TODO: Thêm Doosan driver node khi có
    # doosan_driver_node = Node(
    #     package='dsr_robot2',
    #     executable='dsr_rclpy_trajectory_server_moveit',
    #     ...
    # )

    # TODO: Thêm MoveIt2 khi có
    # moveit_node = ...

    return LaunchDescription([
        gcode_file_arg,
        dry_run_arg,
        robot_speed_factor_arg,
        gcode_executor_node,
        # doosan_driver_node,
    ])
