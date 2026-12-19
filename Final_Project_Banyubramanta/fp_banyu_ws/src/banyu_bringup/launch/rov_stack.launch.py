import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    device_id = DeclareLaunchArgument(
        'device_id', default_value='0',
        description='Indeks perangkat joystick PS3 (cek: ros2 run joy joy_enumerate_devices)',
    )
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Gunakan /clock simulasi Gazebo untuk node vision',
    )
    enable_vision = DeclareLaunchArgument(
        'enable_vision', default_value='true',
        description='Jalankan rov_vision_node (OpenCV QR + pipa + papan huruf)',
    )

    controller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('controller'),
                'launch',
                'controller.launch.py',
            )
        ),
        launch_arguments={'device_id': LaunchConfiguration('device_id')}.items(),
    )

    bridge_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('mavlink_bridge'),
                'launch',
                'rov_control.launch.py',
            )
        ),
        launch_arguments={'launch_joy': 'false'}.items(),
    )

    vision_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rov_vision'),
                'launch',
                'vision.launch.py',
            )
        ),
        condition=IfCondition(LaunchConfiguration('enable_vision')),
        launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
    )

    return LaunchDescription([
        device_id,
        use_sim_time,
        enable_vision,
        controller_launch,
        bridge_launch,
        vision_launch,
    ])
