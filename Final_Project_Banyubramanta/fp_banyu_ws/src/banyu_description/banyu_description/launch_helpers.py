"""Shared launch helpers for banyu_description simulation launch files."""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def configure_gz_env(pkg_share_path: str) -> None:
    """Ensure Gazebo resource, plugin, and version environment variables are set."""
    workspace_path = os.path.dirname(pkg_share_path)
    gz_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    if workspace_path not in gz_resource_path:
        os.environ['GZ_SIM_RESOURCE_PATH'] = f'{workspace_path}:{gz_resource_path}'.strip(':')

    ardupilot_gazebo_path = os.path.expanduser('~/ardupilot_gazebo/build')
    pkg_lib_path = os.path.join(
        os.path.dirname(os.path.dirname(pkg_share_path)), 'lib', 'banyu_description'
    )
    gz_plugin_path = os.environ.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')
    for plugin_dir in (pkg_lib_path, ardupilot_gazebo_path):
        if os.path.exists(plugin_dir) and plugin_dir not in gz_plugin_path:
            gz_plugin_path = f'{plugin_dir}:{gz_plugin_path}'.strip(':')
    os.environ['GZ_SIM_SYSTEM_PLUGIN_PATH'] = gz_plugin_path

    os.environ.setdefault('GZ_VERSION', 'harmonic')


def make_gz_sim_include(world_path: str) -> IncludeLaunchDescription:
    """Return the IncludeLaunchDescription action starting Gazebo Harmonic running."""
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f'-r {world_path}',
            'on_exit_shutdown': 'true',
        }.items(),
    )


def make_bridge_and_camera_nodes(
    bridge_args: list,
    bridge_remappings: list,
    use_sim_time: bool,
    compressed: bool,
) -> list:
    """Return ros_gz_bridge and optional compressed image_transport republish nodes."""
    nodes = [
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            arguments=bridge_args,
            remappings=bridge_remappings,
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        )
    ]
    if compressed:
        for cam in ('front', 'gripper'):
            nodes.append(
                Node(
                    package='image_transport',
                    executable='republish',
                    name=f'{cam}_camera_compressed',
                    arguments=['raw', 'compressed'],
                    remappings=[
                        ('in', f'/{cam}_camera/image_raw'),
                        ('out/compressed', f'/{cam}_camera/image_raw/compressed'),
                    ],
                    parameters=[{'use_sim_time': use_sim_time}],
                    output='screen',
                )
            )
    return nodes


def make_spawn_node(node_name: str, arguments: list) -> Node:
    """Return a ros_gz_sim create node for spawning a model or URDF topic."""
    return Node(
        package='ros_gz_sim',
        executable='create',
        name=node_name,
        arguments=arguments,
        output='screen',
    )


def make_robot_state_publisher(pkg_share_path: str, use_sim_time: bool) -> Node:
    """Return the robot_state_publisher node for vaquita.xacro."""
    urdf_xacro = Command(['xacro ', os.path.join(pkg_share_path, 'urdf', 'vaquita.xacro')])
    return Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(urdf_xacro, value_type=str),
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )


def make_suction_manager_node(use_sim_time: bool) -> Node:
    """Return the sim_suction_manager node."""
    return Node(
        package='banyu_description',
        executable='sim_suction_manager.py',
        name='sim_suction_manager',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )


def make_camera_viewer_node(show_window: bool = True) -> Node:
    """Return the rov_camera_viewer node displaying front and gripper cameras."""
    return Node(
        package='banyu_description',
        executable='rov_camera_viewer.py',
        name='rov_camera_viewer',
        parameters=[{
            'front_topic': '/front_camera/image_raw',
            'gripper_topic': '/gripper_camera/image_raw',
            'show_window': show_window,
        }],
        output='screen',
    )


def make_vision_node(use_sim_time: bool) -> Node:
    """Return the OpenCV computer vision node from the standalone rov_vision package."""
    return Node(
        package='rov_vision',
        executable='rov_vision_node.py',
        name='rov_vision_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            'front_topic': '/front_camera/image_raw',
            'gripper_topic': '/gripper_camera/image_raw',
            'vision_rate_hz': 4.0,
            'publish_debug_image': True,
        }],
        output='screen',
    )
