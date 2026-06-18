from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'rb_6axis_printer3d'

setup(
    name=package_name,
    version='0.1.0',
    # Tìm tất cả Python packages trong src/
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        # Bắt buộc cho ROS2: đăng ký package
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),

        # Config files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your@email.com',
    description='Non-planar FDM 3D printing with Doosan A0509',
    license='MIT',

    # ===== ENTRY POINTS — khai báo các ROS2 node =====
    # Sau khi colcon build, chạy bằng:
    #   ros2 run rb_6axis_printer3d gcode_executor
    entry_points={
        'console_scripts': [
            # Node thực thi G-code trên robot
            'gcode_executor = robot_controller.gcode_executor:main',

            # Script post-processor (chạy offline, không cần robot)
            'postprocessor = postprocessor.postprocessor:main',

            # Node visualization toolpath markers lên RViz
            'visualization_node = visualization.visualization_node:main',
        ],
    },
)
