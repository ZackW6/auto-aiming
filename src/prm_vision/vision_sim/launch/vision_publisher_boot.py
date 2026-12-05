from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Sim camera publisher node - publishes video frames to camera/image_raw topic
        Node(
            package='vision_sim',
            executable='sim_publisher_node',
            name='sim_camera_publisher',
            output='screen',
            emulate_tty=True,
        ),
    ])
