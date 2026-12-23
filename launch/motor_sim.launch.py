import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('rov_motor_sim'), 'config', 'params.yaml')
    return LaunchDescription([
        Node(package='rov_motor_sim', executable='motor_node',
             name='motor_sim', parameters=[params], output='screen'),
    ])
