from pathlib import Path
import re
import xml.etree.ElementTree as ET


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
WORLD = PACKAGE_ROOT / 'worlds' / 'forest2_gz.sdf'


def test_forest2_gz_is_valid_xml_without_classic_plugins():
    root = ET.parse(WORLD).getroot()
    assert root.tag == 'sdf'
    filenames = [plugin.get('filename', '') for plugin in root.findall('.//plugin')]
    assert not any('MrsGazeboCommonResources' in name for name in filenames)
    assert not any('libgazebo' in name for name in filenames)


def test_all_model_uris_have_packaged_model_directories():
    text = WORLD.read_text(encoding='utf-8')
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
