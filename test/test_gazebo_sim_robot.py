from pathlib import Path
import re
import xml.etree.ElementTree as ET

import xacro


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


def test_package_declares_simulation_runtime_dependencies():
    root = ET.parse(PACKAGE_ROOT / 'package.xml').getroot()
    dependencies = {node.text for node in root.findall('exec_depend')}
    assert {
        'controller_manager',
        'diff_drive_controller',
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
    assert 'wheel_separation: 0.297' in text
    assert 'wheel_radius: 0.033' in text
    assert 'use_stamped_vel: false' in text


def test_launch_spawns_robot_controllers_at_approved_pose():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text()
    assert "package='robot_state_publisher'" in source
    assert "package='ros_gz_sim'" in source
    assert "executable='create'" in source
    assert "package='controller_manager'" in source
    assert "'joint_state_broadcaster'" in source
    assert "'diff_cont'" in source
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
