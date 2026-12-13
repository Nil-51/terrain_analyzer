from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('terrain_analyzer'),
        'config',
        'terrain_analyzer.yaml')

    terrain_analyzer_node = Node(
        package='terrain_analyzer',
        executable='terrain_analyzer_node',
        name='terrain_analyzer_node',
        output='screen',
        parameters=[config_file]
    )

    return LaunchDescription([terrain_analyzer_node])