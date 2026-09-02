# Forest3 Gazebo Sim Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Add `forest3` to the Gazebo Sim launcher through `world:=forest3` while preserving `forest2` as the default.

**Architecture:** Create a sanitized Gazebo Sim copy of the Classic forest3 world and reuse the packaged tree asset. Add a pure world-name resolver to the launch module and invoke it through `OpaqueFunction`, so only an explicit allowlist can become a world path and GUI/headless arguments are assembled after launch substitutions resolve.

**Tech Stack:** ROS 2 Lyrical launch, `ros_gz_sim`, Gazebo Sim 10, SDFormat 1.7, pytest, colcon

## Global Constraints

- Preserve `worlds/forest3.world` unchanged.
- Keep `forest2` as the default launch world.
- Accept exactly `forest2` and `forest3` as world names.
- Reuse `models/tree_7`; do not duplicate model assets.
- Do not add a vehicle, ROS bridge, sensor, control, or navigation process.

---

### Task 1: Gazebo Sim-compatible forest3 world

**Files:**
- Modify: `test/test_forest2_gz_migration.py`
- Create: `worlds/forest3_gz.sdf`

**Interfaces:**
- Consumes: `worlds/forest3.world` and packaged `models/tree_7`.
- Produces: `worlds/forest3_gz.sdf`, valid in Gazebo Sim 10.

- [ ] **Step 1: Parameterize the world compatibility tests**

Replace the single-world constant and compatibility tests with:

```python
import pytest


WORLD_NAMES = ('forest2_gz.sdf', 'forest3_gz.sdf')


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
    model_names = set(re.findall(r'model://([^/\\s<]+)', text))
    assert model_names
    missing = [name for name in sorted(model_names)
               if not (PACKAGE_ROOT / 'models' / name).is_dir()]
    assert missing == []


@pytest.mark.parametrize('world_name', WORLD_NAMES)
def test_world_has_no_classic_material_or_saved_state(world_name):
    world = PACKAGE_ROOT / 'worlds' / world_name
    root = ET.parse(world).getroot()
    text = world.read_text(encoding='utf-8')
    assert 'Gazebo.material' not in text
    assert root.find('./world/state') is None
```

Keep the existing tree asset and launch/package tests unchanged.

- [ ] **Step 2: Verify RED**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
```

Expected: three parameterized forest3 cases fail because `worlds/forest3_gz.sdf` is absent.

- [ ] **Step 3: Create and sanitize forest3**

Copy `worlds/forest3.world` to `worlds/forest3_gz.sdf`, then make only these mechanical transformations in the new copy:

1. Remove the complete `mrs_gazebo_static_transform_republisher_plugin` element.
2. Remove the complete `mrs_gazebo_rviz_cam_synchronizer` element.
3. Remove the complete exported `<state world_name='default'>...</state>` element.
4. Replace the Classic grass material script with:

```xml
<material>
  <ambient>0.15 0.35 0.08 1</ambient>
  <diffuse>0.2 0.5 0.1 1</diffuse>
</material>
```

- [ ] **Step 4: Verify GREEN and validate SDFormat**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
gz sdf -k worlds/forest2_gz.sdf
gz sdf -k worlds/forest3_gz.sdf
```

Expected: all tests pass and both validators print `Valid.`.

- [ ] **Step 5: Commit**

```bash
git add worlds/forest3_gz.sdf test/test_forest2_gz_migration.py
git commit -m "feat: add forest3 world for Gazebo Sim"
```

---

### Task 2: Safe world selection launch argument

**Files:**
- Modify: `launch/launch_sim.launch.py`
- Modify: `test/test_forest2_gz_migration.py`

**Interfaces:**
- Produces: `resolve_world_path(world_name: str, package_share: str) -> str`.
- Produces: `ros2 launch gcamp_gazebo launch_sim.launch.py world:=forest2|forest3 gui:=true|false`.

- [ ] **Step 1: Write failing resolver and launch-default tests**

Append:

```python
import importlib.util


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
```

- [ ] **Step 2: Verify RED**

Run the three new tests. Expected: FAIL because `resolve_world_path` and the `world` declaration do not exist.

- [ ] **Step 3: Implement allowlisted selection through OpaqueFunction**

Add this pure resolver:

```python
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
```

Refactor launch construction into an `OpaqueFunction` callback:

```python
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
```

Import `OpaqueFunction`, remove `IfCondition` and `UnlessCondition`, and replace
the two conditional includes with:

```python
OpaqueFunction(
    function=launch_gazebo,
    kwargs={
        'package_share': package_share,
        'gz_launch': gz_launch,
    },
)
```

Declare:

```python
DeclareLaunchArgument(
    'world',
    default_value='forest2',
    description='Simulation world: forest2 or forest3.',
)
```

Keep `GZ_SIM_RESOURCE_PATH`, Gazebo Sim 10, and `gui` default `true` behavior unchanged.

- [ ] **Step 4: Verify GREEN**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
python3 -m py_compile launch/launch_sim.launch.py
```

Expected: all tests pass and compilation exits 0.

- [ ] **Step 5: Commit**

```bash
git add launch/launch_sim.launch.py test/test_forest2_gz_migration.py
git commit -m "feat: select forest worlds from launch"
```

---

### Task 3: Package and runtime verification

**Files:**
- No source changes expected.

**Interfaces:**
- Consumes: installed package from Tasks 1 and 2.
- Produces: runtime evidence for default forest2, selected forest3, and rejected values.

- [ ] **Step 1: Build the isolated package**

Run `colcon build` with the worktree as `--base-paths` and temporary build/install/log directories. Expected: `Finished <<< gcamp_gazebo`.

- [ ] **Step 2: Inspect installed arguments**

Source the isolated install and run:

```bash
ros2 launch gcamp_gazebo launch_sim.launch.py --show-args
```

Expected: `world` defaults to `forest2`; `gui` defaults to `true`.

- [ ] **Step 3: Verify invalid input is rejected**

Run:

```bash
ros2 launch gcamp_gazebo launch_sim.launch.py world:=invalid gui:=false
```

Expected: nonzero exit with `Unsupported world 'invalid'`.

- [ ] **Step 4: Smoke-test forest3 headlessly**

Run Gazebo for 8 seconds with `world:=forest3 gui:=false`. Expected: timeout status 124 with no `failed to load`, unresolved resource, Classic plugin, or `PackageNotFoundError` message.

- [ ] **Step 5: Final checks**

Run:

```bash
pytest -q test/test_forest2_gz_migration.py
gz sdf -k worlds/forest2_gz.sdf
gz sdf -k worlds/forest3_gz.sdf
git diff --check
git status --short
```

Expected: tests pass, both worlds are valid, and the branch is clean.
