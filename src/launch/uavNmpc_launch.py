from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='planner',
            executable='planner',
            name='planner',
            output='log'
        ),
        Node(
            package='nmpc',
            executable='nmpc',
            name='nmpc',
            output='log'
        ),
        Node(
            package='simulator',
            executable='simulator',
            name='simulator',
            output='log'
        ),
    ])