from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('openvla_ros2')
    policy_path = os.path.join(pkg_share, 'config', 'policy.yaml')
    return LaunchDescription([
        Node(
            package='openvla_ros2',
            executable='vla_policy_node',
            name='openvla_policy',
            output='screen',
            parameters=[policy_path, {'use_sim_time': False}],
        ),
    ])
