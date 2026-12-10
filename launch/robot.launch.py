from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    motor_bridge = Node(
        package='motor_bridge',
        executable='motor_bridge',
        name='motor_bridge',
        output='screen',
        parameters=[{
            'port': '/dev/ttyACM0',
            'baud': 115200,
            'wheel_base': 0.30,
            'max_linear_speed': 0.50,
            'pwm_max': 180,
            'cmd_timeout': 0.5
        }]
    )

    obstacle_avoidance = Node(
        package='motor_bridge',
        executable='obstacle_avoidance',
        name='obstacle_avoidance',
        output='screen'
    )

    return LaunchDescription([
        motor_bridge,
        obstacle_avoidance
    ])