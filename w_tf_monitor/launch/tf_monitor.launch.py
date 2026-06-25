# tf_monitor Phase 1 launch
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('w_tf_monitor'), 'config', 'tf_monitor.yaml')
    return LaunchDescription([
        Node(
            package='w_tf_monitor',
            executable='tf_monitor_node',
            name='tf_monitor',
            output='screen',
            parameters=[config],
        ),
    ])
