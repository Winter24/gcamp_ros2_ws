import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


WORLD_FILES = {
    'forest2': 'forest2_gz.sdf',
    'forest3': 'forest3_gz.sdf',
}


def resolve_world_path(world_name, package_share):
    try:
        filename = WORLD_FILES[world_name]
    except KeyError as error:
        supported = ', '.join(WORLD_FILES)
        raise ValueError(
            f'Unsupported world {world_name!r}; choose one of: {supported}'
        ) from error
    return os.path.join(package_share, 'worlds', filename)


def launch_gazebo(context, package_share, gz_launch):
    world_name = LaunchConfiguration('world').perform(context)
    gui_enabled = LaunchConfiguration('gui').perform(context).lower()
    if gui_enabled not in ('true', 'false'):
        raise ValueError("gui must be 'true' or 'false'")

    world_path = resolve_world_path(world_name, package_share)
    gz_args = f'-r {world_path}'
    if gui_enabled == 'false':
        gz_args = f'-s {gz_args}'

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        launch_arguments={'gz_args': gz_args}.items(),
    )]


def generate_launch_description():
    package_share = get_package_share_directory('gcamp_gazebo')
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    model_path = os.path.join(package_share, 'models')
    existing_resources = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource_path = model_path + (
        os.pathsep + existing_resources if existing_resources else '')
    gz_launch = os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
    xacro_path = os.path.join(
        package_share, 'description', 'robot.urdf.xacro')
    bridge_config = os.path.join(
        package_share, 'config', 'gz_bridge.yaml')
    controllers_config = os.path.join(
        package_share, 'config', 'gz_controllers.yaml')
    robot_description = Command([
        'xacro ', xacro_path,
        ' use_ros2_control:=true',
        ' sim_mode:=true',
    ])

    declare_world = DeclareLaunchArgument(
        'world',
        default_value='forest2',
        description='Simulation world: forest2 or forest3.',
    )
    declare_gui = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Open the Gazebo Sim graphical client.',
    )
    pose_arguments = [
        DeclareLaunchArgument(
            'x',
            default_value='0'),
        DeclareLaunchArgument(
            'y',
            default_value='0'),
        DeclareLaunchArgument(
            'z',
            default_value='0.15'),
        DeclareLaunchArgument(
            'roll',
            default_value='0'),
        DeclareLaunchArgument(
            'pitch',
            default_value='0'),
        DeclareLaunchArgument(
            'yaw',
            default_value='0'),
    ]
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=resource_path,
    )
    gazebo = OpaqueFunction(
        function=launch_gazebo,
        kwargs={
            'package_share': package_share,
            'gz_launch': gz_launch,
        },
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
        output='screen',
    )
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'gcamp_robot',
            '-x', LaunchConfiguration('x'),
            '-y', LaunchConfiguration('y'),
            '-z', LaunchConfiguration('z'),
            '-R', LaunchConfiguration('roll'),
            '-P', LaunchConfiguration('pitch'),
            '-Y', LaunchConfiguration('yaw'),
        ],
        output='screen',
    )
    controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster', 'wheel_velocity_controller',
            '--controller-manager-timeout', '60',
            '--switch-timeout', '60',
            '--service-call-timeout', '60',
            '--activate-as-group',
            '--param-file', controllers_config,
        ],
        output='screen',
    )
    diff_drive_adapter = Node(
        package='gcamp_gazebo',
        executable='diff_drive_adapter.py',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[controller_spawner, diff_drive_adapter],
        )
    )
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        declare_world,
        declare_gui,
        *pose_arguments,
        set_resource_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        start_controllers,
        sensor_bridge,
    ])
