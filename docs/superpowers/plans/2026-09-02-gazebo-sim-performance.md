# Gazebo Sim Forest Performance Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Reduce Gazebo Sim interaction lag by replacing high-poly tree collision meshes with trunk cylinders and lowering forest physics from 250 Hz to 100 Hz.

**Architecture:** Keep every existing visual mesh unchanged and alter only tree collision geometry in the packaged model and both inline converted worlds. Pair a 0.01-second physics step with a 100 Hz update rate so the target real-time factor remains one.

**Tech Stack:** SDFormat XML, Gazebo Sim 10, Python pytest with `xml.etree.ElementTree`, `gz sdf` validation.

## Global Constraints

- Tree collision cylinder radius is exactly `0.45 m`.
- Tree collision cylinder length is exactly `8.6 m`.
- Cylinder center is `4.3 m` above the tree model origin and its axis is vertical after the tree model's existing 90-degree roll.
- Tree visual meshes remain unchanged.
- Both worlds use `max_step_size=0.01`, `real_time_update_rate=100`, and `real_time_factor=1`.
- ROS topics, frames, launch arguments, controllers, camera, IMU, and VLP-16 configuration do not change.

---

### Task 1: Replace tree collision meshes with cylinders

**Files:**
- Modify: `test/test_forest2_gz_migration.py`
- Modify: `models/tree_7/model.sdf`
- Modify: `worlds/forest2_gz.sdf`
- Modify: `worlds/forest3_gz.sdf`

**Interfaces:**
- Consumes: inline SDFormat tree models and packaged `tree_7` model.
- Produces: collision geometry containing `<cylinder><radius>0.45</radius><length>8.6</length></cylinder>` at pose `0 4.3 0 1.57079632679 0 0`, while visuals retain `model://tree_7/meshes/tree_7.obj`.

- [ ] **Step 1: Write failing collision tests**

Add helpers and a parametrized test that loads `models/tree_7/model.sdf`, `worlds/forest2_gz.sdf`, and `worlds/forest3_gz.sdf`. For every tree collision, assert `geometry/mesh is None`, cylinder radius is `0.45`, cylinder length is `8.6`, and collision pose is `0 4.3 0 1.57079632679 0 0`. Also assert every corresponding tree visual still contains the original mesh URI.

- [ ] **Step 2: Verify the collision test fails**

Run:

```bash
source /opt/ros/lyrical/setup.bash
pytest -q test/test_forest2_gz_migration.py -k tree_collision
```

Expected: FAIL because current collisions contain mesh geometry.

- [ ] **Step 3: Replace only collision geometry**

For each tree collision in the three SDF files, replace:

```xml
<geometry>
  <mesh>
    <scale>5 5 5</scale>
    <uri>model://tree_7/meshes/tree_7.obj</uri>
  </mesh>
</geometry>
```

with:

```xml
<pose>0 4.3 0 1.57079632679 0 0</pose>
<geometry>
  <cylinder>
    <radius>0.45</radius>
    <length>8.6</length>
  </cylinder>
</geometry>
```

Do not alter any `<visual>` element.

- [ ] **Step 4: Verify collision tests pass**

Run:

```bash
source /opt/ros/lyrical/setup.bash
pytest -q test/test_forest2_gz_migration.py -k tree_collision
gz sdf -k models/tree_7/model.sdf
gz sdf -k worlds/forest2_gz.sdf
gz sdf -k worlds/forest3_gz.sdf
```

Expected: collision tests PASS and all three SDF checks print `Valid.`

- [ ] **Step 5: Commit collision optimization**

```bash
git add test/test_forest2_gz_migration.py models/tree_7/model.sdf worlds/forest2_gz.sdf worlds/forest3_gz.sdf
git commit -m "perf: simplify forest tree collisions"
```

### Task 2: Lower forest physics rate to 100 Hz

**Files:**
- Modify: `test/test_forest2_gz_migration.py`
- Modify: `worlds/forest2_gz.sdf`
- Modify: `worlds/forest3_gz.sdf`

**Interfaces:**
- Consumes: each world's `<physics>` configuration.
- Produces: `max_step_size=0.01`, `real_time_update_rate=100`, and unchanged `real_time_factor=1`.

- [ ] **Step 1: Write failing physics tests**

Add a parametrized test for both world files:

```python
@pytest.mark.parametrize('world_name', ('forest2_gz.sdf', 'forest3_gz.sdf'))
def test_forest_physics_runs_at_100_hz(world_name):
    world = ET.parse(PACKAGE_ROOT / 'worlds' / world_name).getroot().find('world')
    physics = world.find('physics')
    assert physics.findtext('max_step_size') == '0.01'
    assert physics.findtext('real_time_update_rate') == '100'
    assert physics.findtext('real_time_factor') == '1'
```

- [ ] **Step 2: Verify the physics test fails**

Run:

```bash
source /opt/ros/lyrical/setup.bash
pytest -q test/test_forest2_gz_migration.py -k physics_runs_at_100_hz
```

Expected: FAIL with current value `0.004` instead of `0.01`.

- [ ] **Step 3: Update both physics configurations**

In both world files set:

```xml
<max_step_size>0.01</max_step_size>
<real_time_factor>1</real_time_factor>
<real_time_update_rate>100</real_time_update_rate>
```

- [ ] **Step 4: Run full focused verification**

```bash
source /opt/ros/lyrical/setup.bash
pytest -q test/test_forest2_gz_migration.py test/test_gazebo_sim_robot.py test/test_diff_drive_adapter.py
gz sdf -k models/tree_7/model.sdf
gz sdf -k worlds/forest2_gz.sdf
gz sdf -k worlds/forest3_gz.sdf
colcon build --packages-select gcamp_gazebo --symlink-install
git diff --check
```

Expected: all focused tests PASS, all SDF files are valid, the package builds, and `git diff --check` is silent.

- [ ] **Step 5: Commit physics optimization**

```bash
git add test/test_forest2_gz_migration.py worlds/forest2_gz.sdf worlds/forest3_gz.sdf
git commit -m "perf: reduce forest physics rate"
```
