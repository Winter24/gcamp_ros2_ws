import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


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

    return LaunchDescription([
        declare_world,
        declare_gui,
        set_resource_path,
        gazebo,
    ])
