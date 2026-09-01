# Forest2 Gazebo Sim Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Launch and render the standalone `forest2` environment with Gazebo Sim on ROS 2 Lyrical, without any Gazebo Classic dependency.

**Architecture:** Keep the Classic world untouched and install a Gazebo Sim-specific copy with incompatible MRS plugins removed. Package the world's `tree_7` asset, then use a small `ros_gz_sim` launch wrapper that selects GUI or server-only arguments and publishes the package model directory through `GZ_SIM_RESOURCE_PATH`.

**Tech Stack:** ROS 2 Lyrical launch, `ros_gz_sim`, Gazebo Sim 10, SDFormat 1.7, pytest, ament/colcon

## Global Constraints

- Preserve `worlds/forest2.world` as the Gazebo Classic source.
- The migrated world must retain terrain, lighting, and tree models.
- This phase must not spawn the Prius or add ROS bridges, sensors, control, or navigation.
- `gui:=true` opens Gazebo Sim; `gui:=false` runs server-only.
- The launch path must contain no `gazebo_ros`, `GAZEBO_MODEL_PATH`, or `GAZEBO_PLUGIN_PATH` dependency.

## File Map

- Create `test/test_forest2_gz_migration.py`: migration contract tests for the world, packaged resources, and launch source.
- Create `worlds/forest2_gz.sdf`: Gazebo Sim copy of `forest2.world`, excluding the two MRS Classic plugins.
- Create `models/tree_7/`: portable tree mesh, texture, and model metadata referenced by the world.
- Replace `launch/launch_sim.launch.py`: focused Gazebo Sim launcher for the standalone world.
- Modify `package.xml`: declare the runtime dependency on `ros_gz_sim`.

---

### Task 1: Portable Gazebo Sim world

**Files:**
- Create: `test/test_forest2_gz_migration.py`
- Create: `worlds/forest2_gz.sdf`
- Create: `models/tree_7/model.config`
- Create: `models/tree_7/model.sdf`
- Create: `models/tree_7/meshes/tree_7.obj`
- Create: `models/tree_7/meshes/tree_7.mtl`
- Create: `models/tree_7/meshes/Bark___0.jpg`

**Interfaces:**
- Consumes: `worlds/forest2.world` and the existing user asset at `/home/winter24/.gazebo/models/tree_7`.
- Produces: an SDFormat world at `worlds/forest2_gz.sdf` whose `model://tree_7` URI resolves entirely inside `models/`.

- [ ] **Step 1: Write the failing world migration tests**

Create `test/test_forest2_gz_migration.py`:

```python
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
    model_names = set(re.findall(r'model://([^/\\s<]+)', text))
    assert model_names
    missing = [name for name in sorted(model_names)
               if not (PACKAGE_ROOT / 'models' / name).is_dir()]
    assert missing == []


def test_tree_mesh_and_texture_are_packaged():
    tree = PACKAGE_ROOT / 'models' / 'tree_7'
    assert (tree / 'model.config').is_file()
    assert (tree / 'model.sdf').is_file()
    assert (tree / 'meshes' / 'tree_7.obj').is_file()
    assert (tree / 'meshes' / 'tree_7.mtl').is_file()
    assert (tree / 'meshes' / 'Bark___0.jpg').is_file()
```

- [ ] **Step 2: Run the tests and verify the expected failure**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
```

Expected: FAIL because `worlds/forest2_gz.sdf` does not exist.

- [ ] **Step 3: Create the migrated world and package its tree asset**

Copy `worlds/forest2.world` to `worlds/forest2_gz.sdf`. Remove these complete XML elements from the copy only:

```xml
<plugin name='mrs_gazebo_static_transform_republisher_plugin' filename='libMrsGazeboCommonResources_StaticTransformRepublisher.so'/>
```

```xml
<plugin name='mrs_gazebo_rviz_cam_synchronizer' filename='libMrsGazeboCommonResources_RvizCameraSynchronizer.so'>
  <target_frame_id>gazebo_user_camera</target_frame_id>
  <world_origin_frame_id>uav1/gps_origin</world_origin_frame_id>
  <frame_to_follow>uav1::base_link</frame_to_follow>
</plugin>
```

Copy the complete `/home/winter24/.gazebo/models/tree_7` directory into `models/tree_7`. Preserve the filenames and contents exactly because the OBJ, MTL, texture, and `model://tree_7` references depend on one another.

- [ ] **Step 4: Run XML/resource tests and SDFormat validation**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
gz sdf -k worlds/forest2_gz.sdf
```

Expected: pytest reports `3 passed`; `gz sdf` reports that the file is valid and exits 0.

- [ ] **Step 5: Commit the portable world**

```bash
git add test/test_forest2_gz_migration.py worlds/forest2_gz.sdf models/tree_7
git commit -m "feat: add portable forest2 world for Gazebo Sim"
```

---

### Task 2: ROS 2 Lyrical Gazebo Sim launcher

**Files:**
- Modify: `test/test_forest2_gz_migration.py`
- Replace: `launch/launch_sim.launch.py`
- Modify: `package.xml`

**Interfaces:**
- Consumes: installed `worlds/forest2_gz.sdf`, installed `models/`, and `ros_gz_sim/launch/gz_sim.launch.py`.
- Produces: `ros2 launch gcamp_gazebo launch_sim.launch.py gui:=<true|false>`.

- [ ] **Step 1: Add failing launch contract tests**

Append to `test/test_forest2_gz_migration.py`:

```python
def test_launch_uses_ros_gz_sim_and_forest2_gz():
    source = (PACKAGE_ROOT / 'launch' / 'launch_sim.launch.py').read_text(
        encoding='utf-8')
    assert "get_package_share_directory('ros_gz_sim')" in source
    assert "'forest2_gz.sdf'" in source
    assert "'GZ_SIM_RESOURCE_PATH'" in source
    assert "DeclareLaunchArgument(" in source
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
```

- [ ] **Step 2: Run the launch contract tests and verify they fail**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
```

Expected: the three new tests FAIL because the launch still imports `gazebo_ros` and `package.xml` lacks `ros_gz_sim`.

- [ ] **Step 3: Replace the Classic launcher with the Gazebo Sim launcher**

Replace `launch/launch_sim.launch.py` with:

```python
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
```

Add this dependency next to the other `<exec_depend>` entries in `package.xml`:

```xml
<exec_depend>ros_gz_sim</exec_depend>
```

- [ ] **Step 4: Run tests and load the source launch description**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
python3 -m py_compile launch/launch_sim.launch.py
```

Expected: pytest reports `6 passed`; Python compilation exits 0.

- [ ] **Step 5: Commit the Gazebo Sim launch migration**

```bash
git add launch/launch_sim.launch.py package.xml test/test_forest2_gz_migration.py
git commit -m "feat: launch forest2 with ros_gz_sim"
```

---

### Task 3: Installed-package and runtime verification

**Files:**
- No source changes expected.

**Interfaces:**
- Consumes: the package artifacts produced by Tasks 1 and 2.
- Produces: evidence that the installed launch works headlessly and is ready for `gui:=true` use.

- [ ] **Step 1: Build only the migrated package**

Run from `/home/winter24/ros2_ws`:

```bash
source /opt/ros/lyrical/setup.bash
colcon build --packages-select gcamp_gazebo --symlink-install
```

Expected: `Finished <<< gcamp_gazebo` and no build failure.

- [ ] **Step 2: Confirm the new files are installed**

Run:

```bash
test -f install/gcamp_gazebo/share/gcamp_gazebo/worlds/forest2_gz.sdf
test -f install/gcamp_gazebo/share/gcamp_gazebo/models/tree_7/meshes/tree_7.obj
```

Expected: both commands exit 0.

- [ ] **Step 3: Inspect launch arguments from the installed package**

Run:

```bash
source install/setup.bash
ros2 launch gcamp_gazebo launch_sim.launch.py --show-args
```

Expected: output lists `gui` with default value `true`, and no `PackageNotFoundError` for `gazebo_ros`.

- [ ] **Step 4: Smoke-test server-only world loading**

Run:

```bash
timeout --signal=INT 15s ros2 launch gcamp_gazebo launch_sim.launch.py gui:=false
```

Expected: Gazebo Sim starts and loads `forest2_gz.sdf` without missing `MrsGazeboCommonResources`, `tree_7`, or `gazebo_ros` errors. Exit status 124 is expected because `timeout` ends the running simulator.

- [ ] **Step 5: Run the full relevant verification set**

Run from `src/gcamp_ros2_ws`:

```bash
pytest -q test/test_forest2_gz_migration.py
git diff --check
git status --short
```

Expected: `6 passed`; no whitespace errors; only intentional pre-existing user changes, if any, remain uncommitted.

