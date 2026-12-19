import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory('controller'), 'config', 'joy_controller.yaml')

    device_id = DeclareLaunchArgument(
        'device_id', default_value='0',
        description='Indeks joystick (cek: ros2 run joy joy_enumerate_devices)')

    # Driver joystick dari package `joy`; layout axes/buttons standar SDL2 untuk PS3.
    joy = Node(
        package='joy',
        executable='game_controller_node',
        name='game_controller_node',
        output='screen',
        parameters=[{
            'device_id': ParameterValue(LaunchConfiguration('device_id'), value_type=int),
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,
        }],
    )

    controller = Node(
        package='controller',
        executable='joy_controller',
        name='joy_controller',
        output='screen',
        parameters=[params_file],
    )

    return LaunchDescription([device_id, joy, controller])
