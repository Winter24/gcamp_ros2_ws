from pathlib import Path
import xml.etree.ElementTree as ET


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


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
