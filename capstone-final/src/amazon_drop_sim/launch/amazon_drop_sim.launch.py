from launch import LaunchDescription
from launch.actions import ExecuteProcess
import sys

from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(package='amazon_drop_sim', executable='spot_manager', name='spot_manager'),
        Node(package='amazon_drop_sim', executable='robot_manager', name='robot_manager'),
        Node(package='amazon_drop_sim', executable='package_manager', name='package_manager'),
        Node(package='amazon_drop_sim', executable='gui', name='gui')
    ])