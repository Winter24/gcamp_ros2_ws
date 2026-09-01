import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory('gcamp_gazebo')
    ros_gz_share = get_package_share_directory('ros_gz_sim')
    world_path = os.path.join(package_share, 'worlds', 'forest2_gz.sdf')
    model_path = os.path.join(package_share, 'models')
    existing_resources = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource_path = model_path + (
        os.pathsep + existing_resources if existing_resources else '')
    gz_launch = os.path.join(ros_gz_share, 'launch', 'gz_sim.launch.py')
    gui = LaunchConfiguration('gui')

    declare_gui = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Open the Gazebo Sim graphical client.',
    )
    set_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=resource_path,
    )
    with_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        condition=IfCondition(gui),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )
    headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_launch),
        condition=UnlessCondition(gui),
        launch_arguments={'gz_args': f'-s -r {world_path}'}.items(),
    )

    return LaunchDescription([
        declare_gui,
        set_resource_path,
        with_gui,
        headless,
    ])
