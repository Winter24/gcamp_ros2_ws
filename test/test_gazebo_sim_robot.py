from pathlib import Path
import re
import xml.etree.ElementTree as ET

import pytest
import xacro
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def robot_xml(sim_mode):
    document = xacro.process_file(
        str(PACKAGE_ROOT / 'description' / 'robot.urdf.xacro'),
        mappings={
            'use_ros2_control': 'true',
            'sim_mode': 'true' if sim_mode else 'false',
        },
    )
    return document.toxml()


def simulation_robot_root():
    return ET.fromstring(robot_xml(sim_mode=True))


def test_package_declares_simulation_runtime_dependencies():
    root = ET.parse(PACKAGE_ROOT / 'package.xml').getroot()
    dependencies = {node.text for node in root.findall('exec_depend')}
    assert {
        'controller_manager',
        'forward_command_controller',
        'gz_ros2_control',
        'joint_state_broadcaster',
        'robot_state_publisher',
        'ros_gz_bridge',
        'ros_gz_sim',
        'xacro',
    } <= dependencies


def test_sim_xacro_uses_only_gazebo_sim_control():
    xml = robot_xml(sim_mode=True)
    assert 'gz_ros2_control/GazeboSimSystem' in xml
    assert 'libgz_ros2_control-system.so' in xml
    assert 'gz_ros2_control::GazeboSimROS2ControlPlugin' in xml
    assert 'gazebo_ros2_control/GazeboSystem' not in xml
    assert 'libgazebo_ros2_control.so' not in xml


def test_hardware_xacro_keeps_arduino_control():
    xml = robot_xml(sim_mode=False)
    assert 'diffdrive_arduino/DiffDriveArduino' in xml
    assert 'gz_ros2_control/GazeboSimSystem' not in xml


def test_controller_config_preserves_robot_geometry_and_topics():
    text = (PACKAGE_ROOT / 'config' / 'gz_controllers.yaml').read_text()
    assert 'forward_command_controller/ForwardCommandController' in text
    assert 'joints: [left_wheel_joint, right_wheel_joint]' in text
    assert 'interface_name: velocity' in text


def test_launch_spawns_robot_controllers_at_approved_pose():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text()
    assert "package='robot_state_publisher'" in source
    assert "package='ros_gz_sim'" in source
    assert "executable='create'" in source
    assert "package='controller_manager'" in source
    assert "'joint_state_broadcaster'" in source
    assert "'wheel_velocity_controller'" in source
    expected_defaults = {
        'x': '0',
        'y': '0',
        'z': '0.15',
        'roll': '0',
        'pitch': '0',
        'yaw': '0',
    }
    for name, value in expected_defaults.items():
        declaration = rf"'{name}',\s+default_value='{value}'"
        assert re.search(declaration, source)


def test_simulation_uses_native_camera_imu_and_true_vlp16():
    root = simulation_robot_root()
    sensors = root.findall('.//sensor')
    sensor_types = [sensor.get('type') for sensor in sensors]
    assert sensor_types.count('camera') == 1
    assert sensor_types.count('imu') == 1
    assert sensor_types.count('gpu_lidar') == 1
    assert not any(
        'libgazebo' in plugin.get('filename', '')
        for plugin in root.findall('.//plugin')
    )
    lidar = next(sensor for sensor in sensors if sensor.get('type') == 'gpu_lidar')
    assert lidar.findtext('./update_rate') == '10'
    assert lidar.findtext('./lidar/scan/horizontal/samples') == '3600'
    assert lidar.findtext('./lidar/scan/vertical/samples') == '16'
    assert float(lidar.findtext('./lidar/scan/horizontal/min_angle')) == pytest.approx(-3.141592653589793)
    assert float(lidar.findtext('./lidar/scan/horizontal/max_angle')) == pytest.approx(3.141592653589793)


@pytest.mark.parametrize('world_name', ('forest2_gz.sdf', 'forest3_gz.sdf'))
def test_world_loads_required_gazebo_sim_systems(world_name):
    root = ET.parse(PACKAGE_ROOT / 'worlds' / world_name).getroot()
    filenames = {plugin.get('filename') for plugin in root.findall('./world/plugin')}
    assert {
        'gz-sim-physics-system',
        'gz-sim-user-commands-system',
        'gz-sim-scene-broadcaster-system',
        'gz-sim-sensors-system',
        'gz-sim-imu-system',
    } <= filenames


def test_bridge_config_exposes_public_sensor_topics():
    config = yaml.safe_load(
        (PACKAGE_ROOT / 'config' / 'gz_bridge.yaml').read_text())
    by_topic = {entry['ros_topic_name']: entry for entry in config}
    expected = {
        '/clock': ('rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', None),
        '/camera/image_raw': (
            'sensor_msgs/msg/Image', 'gz.msgs.Image', 'camera_link_optical'),
        '/camera/camera_info': (
            'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo',
            'camera_link_optical'),
        '/imu': ('sensor_msgs/msg/Imu', 'gz.msgs.IMU', 'imu_link'),
        '/points_raw': (
            'sensor_msgs/msg/PointCloud2', 'gz.msgs.PointCloudPacked',
            'velodyne'),
    }
    assert set(by_topic) == set(expected)
    for topic, (ros_type, gz_type, frame_id) in expected.items():
        entry = by_topic[topic]
        assert entry['ros_type_name'] == ros_type
        assert entry['gz_type_name'] == gz_type
        assert entry['direction'] == 'GZ_TO_ROS'
        assert entry.get('frame_id') == frame_id
    assert by_topic['/points_raw']['gz_topic_name'] == '/points_raw/points'


def test_launch_starts_configured_parameter_bridge():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text()
    assert "package='ros_gz_bridge'" in source
    assert "executable='parameter_bridge'" in source
    assert "'gz_bridge.yaml'" in source
