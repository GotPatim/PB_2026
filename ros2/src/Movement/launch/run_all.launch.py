from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        #Node(
        #    package='Movement',
        #    executable='esp',
        #    name='esp',
        #    output='screen'
        #),
        Node(
            package='Movement',
            executable='walk',
            #parameters=[{'side_lenght': 2.0, 'linear_speed': 0.2}],
            name='walk',
            output='screen'
        ),
        Node(
            package='Movement',
            executable='hwinterface',
            parameters=[{'port': '/dev/ttyACM0', 'baud': 115200}],
            name='hwinterface',
            output='screen'
        ),
    ])