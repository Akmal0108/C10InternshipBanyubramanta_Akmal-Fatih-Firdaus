import math
import os

from ament_index_python.packages import get_package_share_directory
from banyu_description.launch_helpers import (
    configure_gz_env,
    make_bridge_and_camera_nodes,
    make_camera_viewer_node,
    make_gz_sim_include,
    make_robot_state_publisher,
    make_spawn_node,
    make_suction_manager_node,
    make_vision_node,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    pkg_share_path = get_package_share_directory('banyu_description')
    configure_gz_env(pkg_share_path)

    world_path = LaunchConfiguration('world').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    compressed = LaunchConfiguration('compressed').perform(context).lower() == 'true'
    show_camera = LaunchConfiguration('show_camera').perform(context).lower() == 'true'
    enable_vision = LaunchConfiguration('enable_vision').perform(context).lower() == 'true'
    mission = LaunchConfiguration('mission').perform(context)
    target = LaunchConfiguration('target_wall').perform(context)

    bridge_args = [
        '/camera_front/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/camera_gripper/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/world/kolam/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/vaquita/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/payload/pose@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        '/model/vaquita/servo_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/vaquita/arm_joint_1_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/vaquita/arm_joint_2_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/vaquita/gripper_left_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/vaquita/gripper_right_cmd@std_msgs/msg/Float64]gz.msgs.Double',
        '/model/vaquita/lights_cmd@std_msgs/msg/Bool]gz.msgs.Boolean',
        '/model/vaquita/suction_attach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/vaquita/suction_detach@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/vaquita/suction_attach_internal@std_msgs/msg/Empty]gz.msgs.Empty',
        '/model/vaquita/suction_detach_internal@std_msgs/msg/Empty]gz.msgs.Empty',
    ]
    bridge_remappings = [
        ('/camera_front/image_raw', '/front_camera/image_raw'),
        ('/camera_gripper/image_raw', '/gripper_camera/image_raw'),
        ('/world/kolam/dynamic_pose/info', '/gazebo/dynamic_pose/info'),
    ]

    actions = [
        make_gz_sim_include(world_path),
        *make_bridge_and_camera_nodes(
            bridge_args, bridge_remappings, use_sim_time, compressed
        ),
        make_spawn_node(
            'spawn_kolam',
            [
                '-file', os.path.join(pkg_share_path, 'urdf', 'kolam_kki.sdf'),
                '-name', 'kolam', '-x', '0', '-y', '0', '-z', '-0.9',
            ],
        ),
    ]

    pi = math.pi
    wall_mounts = [
        ('A',  2.45,  0.0,   2.495,  0.0,   pi),
        ('B',  0.0,  -2.45,  0.0,   -2.495, pi / 2),
        ('C',  0.0,   2.45,  0.0,    2.495, -pi / 2),
        ('D', -2.45,  0.0,  -2.495,  0.0,   0.0),
    ]
    comp_pipe_sdf = os.path.join(pkg_share_path, 'urdf', 'comp_pipe.sdf')
    for i, (letter, px, py, lx, ly, pyaw) in enumerate(wall_mounts):
        actions.append(
            make_spawn_node(
                f'spawn_pipa_{i}',
                [
                    '-file', comp_pipe_sdf, '-name', f'pipa_{i}',
                    '-x', str(px), '-y', str(py), '-z', '-0.45',
                    '-R', '0', '-P', '0', '-Y', str(pyaw),
                ],
            )
        )
        actions.append(
            make_spawn_node(
                f'spawn_wall_label_{letter}',
                [
                    '-file', os.path.join(pkg_share_path, 'urdf', f'wall_label_{letter}.sdf'),
                    '-name', f'wall_label_{letter}',
                    '-x', str(lx), '-y', str(ly), '-z', '-0.45',
                    '-R', '0', '-P', '0', '-Y', str(pyaw),
                ],
            )
        )

    wall_configs = {
        'A': {
            'payload': {'x': 2.401810, 'y': 0.005785, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': 3.111171},
            'rov': {'x': 2.15, 'y': 0.0, 'z': -0.25, 'R': 0.0, 'P': 0.0, 'Y': 0.0},
        },
        'B': {
            'payload': {'x': 0.005785, 'y': -2.401810, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': 1.540375},
            'rov': {'x': 0.0, 'y': -2.15, 'z': -0.25, 'R': 0.0, 'P': 0.0, 'Y': -pi / 2},
        },
        'C': {
            'payload': {'x': -0.005785, 'y': 2.401810, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': -1.601218},
            'rov': {'x': 0.0, 'y': 2.15, 'z': -0.25, 'R': 0.0, 'P': 0.0, 'Y': pi / 2},
        },
        'D': {
            'payload': {'x': -2.401810, 'y': -0.005785, 'z': -0.457689, 'R': -0.162566, 'P': -1.089390, 'Y': -0.030422},
            'rov': {'x': -2.15, 'y': 0.0, 'z': -0.25, 'R': 0.0, 'P': 0.0, 'Y': pi},
        },
    }

    payload_sdf = os.path.join(pkg_share_path, 'urdf', 'payload.sdf')
    if mission in ['5', 'autonomous', 'auto']:
        cfg = wall_configs[target]
        payload_pose = dict(cfg['payload'])
        payload_pose['x'] = 0.0
        payload_pose['y'] = 0.0
        backdrop_z = float(payload_pose['z'])
        payload_args = [
            '-file', payload_sdf, '-name', 'payload',
            '-x', str(payload_pose['x']), '-y', str(payload_pose['y']), '-z', str(payload_pose['z']),
            '-R', str(payload_pose['R']), '-P', str(payload_pose['P']), '-Y', str(payload_pose['Y']),
        ]
        rov_args = [
            '-topic', 'robot_description', '-name', 'vaquita',
            '-x', str(cfg['rov']['x']), '-y', str(cfg['rov']['y']), '-z', str(cfg['rov']['z']),
            '-R', str(cfg['rov']['R']), '-P', str(cfg['rov']['P']), '-Y', str(cfg['rov']['Y']),
        ]
    else:
        # Dasar kolam ada di z=-0.95; backdrop_hitam setebal 1.5 mm di z=-0.95..-0.9485.
        # Payload diletakkan rebah dengan pitch=-pi/2 (-1.5708 rad) sehingga permukaan QR
        # dan bagian kaki L yang menonjol menghadap ke ATAS (+Z), tepat di atas backdrop_hitam.
        backdrop_z = -0.95
        payload_pose = {'x': 0.0, 'y': 0.0, 'z': -0.948, 'Y': 0.0}
        payload_args = [
            '-file', payload_sdf, '-name', 'payload',
            '-x', str(payload_pose['x']), '-y', str(payload_pose['y']), '-z', str(payload_pose['z']),
            '-R', '0', '-P', '-1.5708', '-Y', str(payload_pose['Y']),
        ]
        rov_args = [
            '-topic', 'robot_description', '-name', 'vaquita',
            '-x', '0', '-y', '0', '-z', '-0.25',
            '-R', '0', '-P', '0', '-Y', '0',
        ]

    rov_spawn_node = make_spawn_node('ROV_KKI', rov_args)
    actions.extend([
        make_spawn_node('spawn_payload', payload_args),
        make_spawn_node(
            'spawn_backdrop_hitam',
            [
                '-file', os.path.join(pkg_share_path, 'urdf', 'backdrop_hitam.sdf'),
                '-name', 'backdrop_hitam',
                '-x', str(payload_pose['x']), '-y', str(payload_pose['y']),
                '-z', str(backdrop_z),
                '-R', '1.57', '-P', '0', '-Y', str(payload_pose['Y']),
            ],
        ),
        make_robot_state_publisher(pkg_share_path, use_sim_time),
        rov_spawn_node,
        make_suction_manager_node(use_sim_time),
        make_camera_viewer_node(show_window=show_camera),
    ])

    if enable_vision:
        actions.append(make_vision_node(use_sim_time))

    actions.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=rov_spawn_node,
                on_exit=[
                    ExecuteProcess(
                        cmd=[
                            'gz', 'topic', '-t', '/model/vaquita/suction_detach',
                            '-m', 'gz.msgs.Empty', '-p', ' ',
                        ],
                        name='gz_initial_detach',
                        output='log',
                    )
                ],
            )
        ),
    )

    return actions


def generate_launch_description():
    default_world = os.path.join(
        get_package_share_directory('banyu_description'), 'worlds', 'world.sdf'
    )
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('compressed', default_value='true'),
        DeclareLaunchArgument('show_camera', default_value='true'),
        DeclareLaunchArgument('enable_vision', default_value='false'),
        DeclareLaunchArgument(
            'mission', default_value='1', choices=['1', '5', 'autonomous']
        ),
        DeclareLaunchArgument(
            'target_wall', default_value='D', choices=['A', 'B', 'C', 'D']
        ),
        OpaqueFunction(function=launch_setup),
    ])
