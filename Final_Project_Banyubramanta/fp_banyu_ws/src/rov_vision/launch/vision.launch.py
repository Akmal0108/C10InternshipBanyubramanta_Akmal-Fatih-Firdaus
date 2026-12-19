from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Gunakan /clock simulasi Gazebo',
    )
    front_topic = DeclareLaunchArgument(
        'front_topic', default_value='/front_camera/image_raw',
        description='Topic kamera depan ROV',
    )
    gripper_topic = DeclareLaunchArgument(
        'gripper_topic', default_value='/gripper_camera/image_raw',
        description='Topic kamera atas gripper ROV',
    )
    vision_rate_hz = DeclareLaunchArgument(
        'vision_rate_hz', default_value='4.0',
        description='Frekuensi pemrosesan vision (Hz, bergantian front/gripper)',
    )
    publish_debug_image = DeclareLaunchArgument(
        'publish_debug_image', default_value='true',
        description='Publikasikan overlay deteksi ke /vision/debug_image',
    )

    vision_node = Node(
        package='rov_vision',
        executable='rov_vision_node.py',
        name='rov_vision_node',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'front_topic': LaunchConfiguration('front_topic'),
            'gripper_topic': LaunchConfiguration('gripper_topic'),
            'vision_rate_hz': ParameterValue(LaunchConfiguration('vision_rate_hz'), value_type=float),
            'publish_debug_image': ParameterValue(LaunchConfiguration('publish_debug_image'), value_type=bool),
        }],
    )

    return LaunchDescription([
        use_sim_time,
        front_topic,
        gripper_topic,
        vision_rate_hz,
        publish_debug_image,
        vision_node,
    ])
