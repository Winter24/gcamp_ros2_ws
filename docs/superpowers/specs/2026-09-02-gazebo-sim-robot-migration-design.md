# Gazebo Sim Robot Migration Design

## Goal

Spawn and operate `description/robot.urdf.xacro` in the Gazebo Sim versions of
`forest2` and `forest3`. The migrated robot must provide differential-drive
control, joint states, odometry, camera images, IMU data, and a correctly
configured VLP-16 point cloud through stable ROS 2 interfaces.

## Compatibility Boundary

The xacro remains shared between physical-robot and simulation use. Hardware
mode continues to use `diffdrive_arduino/DiffDriveArduino`. Simulation mode
uses Gazebo Sim-native sensors and
`gz_ros2_control/GazeboSimSystem`; it contains no `libgazebo_ros_*`,
`gazebo_ros2_control/GazeboSystem`, or other Gazebo Classic plugin.

The migration targets ROS 2 Lyrical and Gazebo Sim 10. It requires the Lyrical
packages providing `gz_ros2_control`, `ros2_controllers`, `ros_gz_sim`, and
`ros_gz_bridge`.

## Runtime Architecture

`launch_sim.launch.py` remains the single entry point. It selects and starts
`forest2_gz.sdf` or `forest3_gz.sdf`, processes `robot.urdf.xacro` with
`sim_mode:=true`, starts `robot_state_publisher`, creates the robot in Gazebo
from `robot_description`, loads the controller manager through the
`gz_ros2_control` model plugin, spawns the joint-state and differential-drive
controllers, and runs a parameter bridge for clock and sensor data.

Startup that depends on the robot entity or controller manager will be
sequenced instead of relying on fixed sleeps where a process-exit or service
availability boundary is available.

## Spawn Interface

The launch accepts pose arguments with these defaults:

```text
x=0
y=0
z=0.15
roll=0
pitch=0
yaw=0
```

The existing `world:=forest2|forest3` and `gui:=true|false` interface remains
available, with `forest2` and `true` as their respective defaults.

## Control

Simulation ros2_control exposes velocity commands and position/velocity states
for `left_wheel_joint` and `right_wheel_joint`. The controller configuration
uses a joint-state broadcaster and differential-drive controller with the
existing wheel separation of `0.297 m` and wheel radius of `0.033 m`.

The public velocity command is an unstamped `geometry_msgs/Twist` on
`/cmd_vel`. The controller publishes `nav_msgs/Odometry` on `/odom` and
`sensor_msgs/JointState` on `/joint_states`. Remappings or controller parameters
will hide controller-private topic names from consumers.

## Sensors and Bridges

Camera, IMU, and lidar are native Gazebo Sim sensors. The Gazebo Sim Sensors
system is present in each simulation world so they update under server-only and
GUI operation.

The public ROS topics are:

```text
/camera/image_raw        sensor_msgs/msg/Image
/camera/camera_info      sensor_msgs/msg/CameraInfo
/imu                     sensor_msgs/msg/Imu
/points_raw              sensor_msgs/msg/PointCloud2
/clock                   rosgraph_msgs/msg/Clock
```

The parameter bridge explicitly maps each Gazebo Transport message type to its
ROS type. Sensor frame IDs remain `camera_link_optical`, `imu_link`, and
`velodyne`.

The VLP-16 configuration uses 16 vertical samples, a 360-degree horizontal
field of view, 10 Hz update rate, and the existing range limits. This
intentionally corrects the Classic configuration's 64 vertical samples.

## Delivery Stages

### Stage 1: Spawn and TF

Produce a valid simulation URDF, spawn it at the configured pose, and verify
the entity and transforms from the base through all sensor frames.

### Stage 2: Differential Drive

Load `gz_ros2_control`, activate the joint-state and differential-drive
controllers, command `/cmd_vel`, and verify wheel state and odometry output.

ROS 2 Lyrical's packaged `diff_drive_controller` rejects valid positive wheel
geometry during parameter initialization. The simulation therefore uses
`forward_command_controller/ForwardCommandController` for the two wheel
velocity interfaces. A package-owned `diff_drive_adapter.py` converts public
`geometry_msgs/Twist` commands to wheel angular velocities and integrates wheel
joint positions into `/odom` plus the `odom` to `base_link` transform. This
keeps `gz_ros2_control` and all public interfaces while avoiding the broken
controller binary.

### Stage 3: Sensors and Bridge

Enable native camera, IMU, and GPU lidar sensors; bridge their output and clock;
verify topic types, frame IDs, and live message rates.

### Stage 4: Integrated Bringup

Verify one-command headless and GUI bringup in both supported worlds, including
pose overrides and clear failures for unsupported worlds or missing runtime
dependencies.

## Validation

Static tests will verify xacro modes, absence of Classic plugins in simulation,
VLP-16 geometry, controller parameters, bridge mappings, launch defaults, and
dependency declarations. Runtime checks will validate xacro expansion, package
build and install, world loading, entity creation, active controllers, wheel
motion, odometry, TF, and receipt of camera, camera-info, IMU, point-cloud, and
clock messages. Headless smoke tests must contain no unresolved resource or
plugin errors.
