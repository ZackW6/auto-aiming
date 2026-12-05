from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pose_estimator',
            executable='PoseEstimatorNode',
            name='pose_estimator',
            output='screen',
            emulate_tty=True,
        )
    ])