from pathlib import Path
import importlib.util
import math
import os

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def load_adapter():
    path = PACKAGE_ROOT / 'launch' / 'diff_drive_adapter.py'
    spec = importlib.util.spec_from_file_location('diff_drive_adapter', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_straight_command_gives_equal_wheel_velocities():
    velocities = load_adapter().wheel_angular_velocities(
        0.5, 0.0, wheel_separation=0.297, wheel_radius=0.033)
    assert velocities == pytest.approx((0.5 / 0.033, 0.5 / 0.033))


def test_rotation_command_gives_opposite_wheel_velocities():
    left, right = load_adapter().wheel_angular_velocities(
        0.0, 1.0, wheel_separation=0.297, wheel_radius=0.033)
    assert left == pytest.approx(-right)
    assert right == pytest.approx(0.297 / (2 * 0.033))


def test_odometry_integrates_straight_wheel_positions():
    pose = load_adapter().integrate_pose(
        0.0, 0.0, 0.0, 1.0, 1.0,
        wheel_separation=0.297, wheel_radius=0.033)
    assert pose == pytest.approx((0.033, 0.0, 0.0))


def test_odometry_integrates_rotation():
    x, y, yaw = load_adapter().integrate_pose(
        0.0, 0.0, 0.0, -1.0, 1.0,
        wheel_separation=0.297, wheel_radius=0.033)
    assert x == pytest.approx(0.0)
    assert y == pytest.approx(0.0)
    assert yaw == pytest.approx(2 * 0.033 / 0.297)
    assert -math.pi <= yaw <= math.pi


def test_launch_uses_grouped_controller_spawner_and_adapter():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text()
    assert "'joint_state_broadcaster', 'wheel_velocity_controller'" in source
    assert "'--activate-as-group'" in source
    assert "'--switch-timeout', '60'" in source
    assert "'--service-call-timeout', '60'" in source
    assert "'--param-file', controllers_config" in source
    assert "executable='diff_drive_adapter.py'" in source


def test_installed_adapter_source_is_executable():
    adapter = PACKAGE_ROOT / 'launch' / 'diff_drive_adapter.py'
    assert os.access(adapter, os.X_OK)


def test_adapter_handles_keyboard_interrupt_cleanly():
    source = (PACKAGE_ROOT / 'launch' / 'diff_drive_adapter.py').read_text()
    assert 'except KeyboardInterrupt:' in source
