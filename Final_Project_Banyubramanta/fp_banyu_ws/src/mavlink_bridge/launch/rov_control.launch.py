from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    device_id = DeclareLaunchArgument(
        'device_id',
        default_value='0',
        description='Indeks joystick (cek: ros2 run joy joy_enumerate_devices)',
    )

    launch_joy = DeclareLaunchArgument(
        'launch_joy',
        default_value='true',
        description='Jalankan driver joystick (game_controller_node) bersama mavlink_bridge',
    )

    input_mode = DeclareLaunchArgument(
        'input_mode',
        default_value='auto',
        description='Mode input mavlink_bridge: auto, joy, atau cmd_vel',
    )

    # Driver joystick dari package `joy`; layout axes/buttons konsisten untuk Xbox.
    joy = Node(
        package='joy',
        executable='game_controller_node',
        name='game_controller_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('launch_joy')),
        parameters=[{
            'device_id': ParameterValue(LaunchConfiguration('device_id'), value_type=int),
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,
        }],
    )

    mavlink_bridge = Node(
        package='mavlink_bridge',
        executable='mavlink_bridge_node',
        name='mavlink_bridge_node',
        output='screen',
        parameters=[{
            'input_mode': LaunchConfiguration('input_mode'),
        }],
    )

    return LaunchDescription([device_id, launch_joy, input_mode, joy, mavlink_bridge])
