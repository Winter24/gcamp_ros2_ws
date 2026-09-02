from pathlib import Path
import importlib.util
import re
import xml.etree.ElementTree as ET

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORLD_NAMES = ('forest2_gz.sdf', 'forest3_gz.sdf')


def tree_models(path):
    root = ET.parse(path).getroot()
    return [
        model for model in root.findall('.//model')
        if model.get('name', '').startswith('Tree 7')
    ]


@pytest.mark.parametrize('world_name', WORLD_NAMES)
def test_gz_world_is_valid_xml_without_classic_plugins(world_name):
    world = PACKAGE_ROOT / 'worlds' / world_name
    root = ET.parse(world).getroot()
    assert root.tag == 'sdf'
    filenames = [plugin.get('filename', '') for plugin in root.findall('.//plugin')]
    assert not any('MrsGazeboCommonResources' in name for name in filenames)
    assert not any('libgazebo' in name for name in filenames)


@pytest.mark.parametrize('world_name', WORLD_NAMES)
def test_all_model_uris_have_packaged_model_directories(world_name):
    world = PACKAGE_ROOT / 'worlds' / world_name
    text = world.read_text(encoding='utf-8')
    model_names = set(re.findall(r'model://([^/\s<]+)', text))
    assert model_names
    missing = [
        name for name in sorted(model_names)
        if not (PACKAGE_ROOT / 'models' / name).is_dir()
    ]
    assert missing == []


def test_tree_mesh_and_texture_are_packaged():
    tree = PACKAGE_ROOT / 'models' / 'tree_7'
    assert (tree / 'model.config').is_file()
    assert (tree / 'model.sdf').is_file()
    assert (tree / 'meshes' / 'tree_7.obj').is_file()
    assert (tree / 'meshes' / 'tree_7.mtl').is_file()
    assert (tree / 'meshes' / 'Bark___0.jpg').is_file()


@pytest.mark.parametrize('sdf_path', (
    PACKAGE_ROOT / 'models' / 'tree_7' / 'model.sdf',
    *(PACKAGE_ROOT / 'worlds' / name for name in WORLD_NAMES),
))
def test_tree_collision_is_simple_cylinder_and_visual_keeps_mesh(sdf_path):
    models = tree_models(sdf_path)
    assert models
    for model in models:
        collision = model.find('./link/collision')
        assert collision is not None
        assert collision.find('./geometry/mesh') is None
        assert collision.findtext('./geometry/cylinder/radius') == '0.45'
        assert collision.findtext('./geometry/cylinder/length') == '8.6'
        assert collision.findtext('./pose') == '0 4.3 0 1.57079632679 0 0'
        assert model.findtext('./link/visual/geometry/mesh/uri') == (
            'model://tree_7/meshes/tree_7.obj')


@pytest.mark.parametrize('world_name', WORLD_NAMES)
def test_world_has_no_classic_material_or_saved_state(world_name):
    world = PACKAGE_ROOT / 'worlds' / world_name
    root = ET.parse(world).getroot()
    text = world.read_text(encoding='utf-8')
    assert 'Gazebo.material' not in text
    assert root.find('./world/state') is None


@pytest.mark.parametrize('world_name', WORLD_NAMES)
def test_forest_physics_runs_at_100_hz(world_name):
    root = ET.parse(PACKAGE_ROOT / 'worlds' / world_name).getroot()
    physics = root.find('./world/physics')
    assert physics is not None
    assert physics.findtext('max_step_size') == '0.01'
    assert physics.findtext('real_time_update_rate') == '100'
    assert physics.findtext('real_time_factor') == '1'


def test_launch_uses_ros_gz_sim_and_forest2_gz():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text(
        encoding='utf-8')
    assert "get_package_share_directory('ros_gz_sim')" in source
    assert "'forest2_gz.sdf'" in source
    assert "'GZ_SIM_RESOURCE_PATH'" in source
    assert 'DeclareLaunchArgument(' in source
    assert "'gui'" in source


def test_launch_has_no_gazebo_classic_dependencies():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text(
        encoding='utf-8')
    forbidden = (
        'gazebo_ros',
        'GAZEBO_MODEL_PATH',
        'GAZEBO_PLUGIN_PATH',
        'gzserver.launch.py',
        'gzclient.launch.py',
    )
    assert not any(item in source for item in forbidden)


def test_package_declares_ros_gz_sim_runtime_dependency():
    root = ET.parse(PACKAGE_ROOT / 'package.xml').getroot()
    dependencies = {element.text for element in root.findall('exec_depend')}
    assert 'ros_gz_sim' in dependencies


def load_launch_module():
    path = PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py'
    spec = importlib.util.spec_from_file_location('launch_sim', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_world_resolver_maps_supported_worlds():
    resolver = load_launch_module().resolve_world_path
    assert resolver('forest2', '/share') == '/share/worlds/forest2_gz.sdf'
    assert resolver('forest3', '/share') == '/share/worlds/forest3_gz.sdf'


def test_world_resolver_rejects_unsupported_world():
    resolver = load_launch_module().resolve_world_path
    with pytest.raises(ValueError, match='Unsupported world'):
        resolver('../other', '/share')


def test_forest2_remains_the_declared_default():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text(
        encoding='utf-8')
    assert "default_value='forest2'" in source
