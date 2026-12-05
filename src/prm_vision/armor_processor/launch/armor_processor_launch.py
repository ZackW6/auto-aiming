from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # armor_processor startup
        Node(
            package='armor_processor',
            executable='processor_node',
            name='armor_processor',
            output='screen',
            emulate_tty=True,
        ),
    ])
