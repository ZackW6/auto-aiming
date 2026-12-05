from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Armor detector node - subscribes to camera/image_raw and processes frames
        Node(
            package='opencv_armor_detector',
            executable='OpenCVArmorDetectorNode',
            name='armor_detector',
            output='screen',
            emulate_tty=True,
        ),
    ])
