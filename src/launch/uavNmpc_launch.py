from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='planner',
            executable='planner',
            name='planner'
        ),
        Node(
            package='nmpc',
            executable='nmpc',
            name='nmpc'
        ),
        Node(
            package='simulator',
            executable='simulator',
            name='simulator'
        ),
    ])