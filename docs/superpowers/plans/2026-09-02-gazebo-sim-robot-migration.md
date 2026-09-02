# Gazebo Sim Robot Migration Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Spawn and operate the GCAMP differential-drive robot in both Gazebo Sim forest worlds with control, odometry, camera, IMU, and a true 16-channel VLP-16.

**Architecture:** Keep one xacro for hardware and simulation, selecting Gazebo Sim hardware and native sensors only when `sim_mode:=true`. Gazebo owns physics and sensors, `gz_ros2_control` owns wheel control, `ros_gz_sim create` spawns `robot_description`, and a YAML-configured `ros_gz_bridge` exposes stable ROS topics.

**Tech Stack:** ROS 2 Lyrical, Gazebo Sim 10, `gz_ros2_control`, `ros2_controllers`, `ros_gz_sim`, `ros_gz_bridge`, xacro, pytest, colcon

## Global Constraints

- Preserve hardware mode with `diffdrive_arduino/DiffDriveArduino`.
- Keep `world:=forest2|forest3`; `forest2` remains the default.
- Spawn defaults: `x=0`, `y=0`, `z=0.15`, `roll=0`, `pitch=0`, `yaw=0`.
- Public topics: `/cmd_vel`, `/odom`, `/joint_states`, `/camera/image_raw`, `/camera/camera_info`, `/imu`, `/points_raw`, `/clock`.
- Frames: `camera_link_optical`, `imu_link`, `velodyne`.
- VLP-16: 16 vertical samples, 360 degrees horizontal, 10 Hz.
- Simulation output contains no Gazebo Classic plugin.

---

### Task 1: Dependencies and migration contract

**Files:**
- Create: `test/test_gazebo_sim_robot.py`
- Modify: `package.xml`

**Interfaces:** Produces installed control plugins and a test contract used by all later tasks.

- [ ] **Step 1: Write a failing manifest test**

Create a pytest that parses `package.xml` and requires these `exec_depend` values: `controller_manager`, `diff_drive_controller`, `gz_ros2_control`, `joint_state_broadcaster`, `robot_state_publisher`, `ros_gz_bridge`, `ros_gz_sim`, and `xacro`.

- [ ] **Step 2: Verify RED**

Run `pytest -q test/test_gazebo_sim_robot.py`. Expected: dependency assertion fails.

- [ ] **Step 3: Add dependencies and install binaries**

Add the missing manifest entries, then run:

```bash
sudo apt update
sudo apt install ros-lyrical-gz-ros2-control ros-lyrical-ros2-controllers
ros2 pkg prefix gz_ros2_control
ros2 pkg prefix diff_drive_controller
ros2 pkg prefix joint_state_broadcaster
```

Expected: all prefixes resolve to `/opt/ros/lyrical`.

- [ ] **Step 4: Verify GREEN and commit**

Run the focused test, then commit `package.xml` and the test as `build: add Gazebo Sim robot dependencies`.

---

### Task 2: Spawn and differential-drive control

**Files:**
- Modify: `test/test_gazebo_sim_robot.py`
- Modify: `description/robot.urdf.xacro`
- Modify: `description/ros2_control.xacro`
- Create: `config/gz_controllers.yaml`
- Modify: `launch/launch_sim.launch.py`

**Interfaces:** Produces entity `gcamp_robot`, `/robot_description`, TF, active `joint_state_broadcaster` and `diff_cont`, `/cmd_vel`, `/odom`, and `/joint_states`.

- [ ] **Step 1: Write failing xacro, controller, and launch tests**

Expand hardware and simulation modes with `xacro.process_file`. Assert simulation contains:

```xml
<plugin>gz_ros2_control/GazeboSimSystem</plugin>
<plugin filename="libgz_ros2_control-system.so"
        name="gz_ros2_control::GazeboSimROS2ControlPlugin">
```

Assert simulation excludes `gazebo_ros2_control/GazeboSystem` and `libgazebo_ros2_control.so`; hardware retains `diffdrive_arduino/DiffDriveArduino`. Assert `gz_controllers.yaml` has wheel separation `0.297`, radius `0.033`, and `use_stamped_vel: false`. Assert launch contains robot-state publisher, `ros_gz_sim/create`, both controller spawners, and all approved pose defaults. Verify RED.

- [ ] **Step 2: Implement dual-mode ros2_control**

Keep Arduino control under `unless sim_mode`. Under `if sim_mode`, define velocity command and position/velocity state interfaces for both wheel joints using `gz_ros2_control/GazeboSimSystem`. Load `libgz_ros2_control-system.so` with `config/gz_controllers.yaml`. Add plugin remaps `/diff_cont/cmd_vel_unstamped:=/cmd_vel` and `/diff_cont/odom:=/odom`.

- [ ] **Step 3: Create controller configuration**

Define controller manager update rate 50 Hz, `joint_state_broadcaster/JointStateBroadcaster`, and `diff_drive_controller/DiffDriveController`. Configure the two wheel names, geometry, `base_link`, `odom`, 50 Hz publication, odom TF enabled, and unstamped velocity input.

- [ ] **Step 4: Extend launch**

Process xacro using:

```python
Command(['xacro ', xacro_path,
         ' use_ros2_control:=true', ' sim_mode:=true'])
```

Start `robot_state_publisher` with simulation time. Add six pose arguments. Spawn `gcamp_robot` using `ros_gz_sim create -topic robot_description` and those pose values. On successful create-process exit, start `controller_manager` spawners for `joint_state_broadcaster` and `diff_cont`, each with `--controller-manager-timeout 60`.

- [ ] **Step 5: Verify and commit**

```bash
pytest -q test/test_gazebo_sim_robot.py
xacro description/robot.urdf.xacro use_ros2_control:=true sim_mode:=true > /tmp/gcamp-sim.urdf
check_urdf /tmp/gcamp-sim.urdf
python3 -m py_compile launch/launch_sim.launch.py
```

Commit as `feat: spawn and control robot in Gazebo Sim`.

---

### Task 3: Native sensors and ROS bridge

**Files:**
- Modify: `test/test_gazebo_sim_robot.py`
- Modify: `description/camera.xacro`
- Modify: `description/imu.xacro`
- Modify: `description/vlp_16.xacro`
- Modify: `worlds/forest2_gz.sdf`
- Modify: `worlds/forest3_gz.sdf`
- Create: `config/gz_bridge.yaml`
- Modify: `launch/launch_sim.launch.py`

**Interfaces:** Produces ROS camera, camera-info, IMU, point-cloud, and clock topics from native Gazebo Transport data.

- [ ] **Step 1: Write failing sensor/system/bridge tests**

Assert simulation xacro has exactly one camera, IMU, and `gpu_lidar`; no `libgazebo` filename; VLP vertical samples `16`, horizontal `-pi/+pi`, rate `10`. For both worlds assert these filenames:

```text
gz-sim-physics-system
gz-sim-user-commands-system
gz-sim-scene-broadcaster-system
gz-sim-sensors-system
gz-sim-imu-system
```

Parse bridge YAML and require exact topics/types/directions/frame IDs from the spec. Assert launch starts `ros_gz_bridge/parameter_bridge`. Verify RED.

- [ ] **Step 2: Replace Classic sensor plugins**

Keep links and fixed joints. Emit sensors only in simulation mode:

- Camera: native `camera`, `/camera/image_raw`, 640x480 RGB, 10 Hz, existing FOV/range, no plugin child.
- IMU: native `imu`, `/imu`, 200 Hz, `gz_frame_id=imu_link`, no plugin child.
- VLP-16: native `gpu_lidar` with `<lidar>`, `/points_raw`, `gz_frame_id=velodyne`, 3600 horizontal samples, 16 vertical samples, existing angles/ranges, 10 Hz.

- [ ] **Step 3: Add explicit world systems**

Add the five plugins listed in Step 1 to both Gazebo Sim worlds. Configure the Sensors system with `<render_engine>ogre2</render_engine>`. Validate both using `gz sdf -k`.

- [ ] **Step 4: Create bridge YAML**

Create five `GZ_TO_ROS` mappings:

| ROS topic | ROS type | Gazebo type | Frame override |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/msg/Clock` | `gz.msgs.Clock` | none |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `gz.msgs.Image` | `camera_link_optical` |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | `gz.msgs.CameraInfo` | `camera_link_optical` |
| `/imu` | `sensor_msgs/msg/Imu` | `gz.msgs.IMU` | `imu_link` |
| `/points_raw` | `sensor_msgs/msg/PointCloud2` | `gz.msgs.PointCloudPacked` | `velodyne` |

Start `ros_gz_bridge parameter_bridge` from launch with the installed config file and simulation time.

- [ ] **Step 5: Verify and commit**

Run focused pytest, xacro/check_urdf, both SDF validators, YAML parsing, and launch compilation. Commit as `feat: bridge Gazebo Sim robot sensors`.

---

### Task 4: Lyrical differential-drive adapter and integrated verification

**Files:**
- Create: `launch/diff_drive_adapter.py`
- Create: `test/test_diff_drive_adapter.py`
- Modify: `config/gz_controllers.yaml`
- Modify: `launch/launch_sim.launch.py`
- Modify: `CMakeLists.txt`
- Modify: `package.xml`

**Interfaces:** Consumes `/cmd_vel` and `/joint_states`; publishes
`/wheel_velocity_controller/commands`, `/odom`, and odom TF. Produces
one-command working robot simulation in both worlds.

- [ ] **Step 1: Write failing kinematics and integration tests**

Test straight, rotational, and curved Twist-to-wheel conversion using wheel
separation `0.297` and radius `0.033`. Test straight and rotational odometry
integration from left/right wheel deltas. Assert launch starts the adapter and
one grouped controller spawner with a 60-second switch timeout. Verify RED.

- [ ] **Step 2: Replace the broken Lyrical controller**

Configure `forward_command_controller/ForwardCommandController` as
`wheel_velocity_controller` for both wheel joints with interface `velocity`.
Replace the manifest dependency on `diff_drive_controller` with
`forward_command_controller`.

- [ ] **Step 3: Implement and launch the adapter**

Implement standard differential-drive inverse kinematics, joint-position
odometry, a 0.5-second command timeout, `/odom`, and odom TF. Install the script
through CMake. Spawn joint-state and wheel-velocity controllers together with
`--activate-as-group --switch-timeout 60`, then start the adapter.

- [ ] **Step 4: Build isolated install**

Use the worktree as `--base-paths` and temporary build/install/log directories. Expect `Finished <<< gcamp_gazebo`.

- [ ] **Step 5: Verify forest2 spawn and control**

Launch `world:=forest2 gui:=false`. Verify `gcamp_robot` exists, both controllers are active, `/cmd_vel` has a subscriber, and `/joint_states` plus `/odom` publish. Send 0.5 m/s on `/cmd_vel` for two seconds and verify odometry displacement and nonzero wheel velocity.

- [ ] **Step 6: Verify sensor data and frames**

Receive one message on all five bridged topics. Verify types and frames, TF from `base_link` to every sensor frame, camera and VLP near 10 Hz, and continuous IMU output.

- [ ] **Step 7: Verify forest3 and pose override**

Launch headless with `world:=forest3 x:=1 y:=2 z:=0.15 yaw:=1.57`. Verify spawn, controllers, and one message from every sensor without missing plugin/resource errors.

- [ ] **Step 8: Fresh completion checks**

Run focused tests, xacro/check_urdf, both SDF validators, isolated build, and headless smoke tests. Run `git diff --check` and require a clean branch. Record the unrelated full-suite blocker if `torch` remains unavailable.
