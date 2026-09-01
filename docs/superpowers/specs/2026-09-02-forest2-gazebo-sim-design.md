# Forest2 Gazebo Sim Migration Design

## Goal

Run the `forest2` environment with the Gazebo Sim version supplied by ROS 2
Lyrical. This first migration step only needs to render the world correctly; it
does not spawn the Prius or provide ROS bridges, sensors, control, or navigation.

## Approach

Preserve `worlds/forest2.world` as the Gazebo Classic source and add a separate
`worlds/forest2_gz.sdf` for Gazebo Sim. The Gazebo Sim copy will remove the two
MRS Gazebo Classic world plugins while retaining the terrain, lighting, and tree
models.

Rewrite `launch/launch_sim.launch.py` around `ros_gz_sim` instead of
`gazebo_ros`. The launch file will:

- select `forest2_gz.sdf` by default;
- include `ros_gz_sim/launch/gz_sim.launch.py`;
- add the package's `models` directory to `GZ_SIM_RESOURCE_PATH`;
- support `gui:=true` for the Gazebo client and `gui:=false` for server-only
  operation;
- contain no Gazebo Classic package lookup, environment variable, node, or
  plugin setup.

## Runtime Flow

`ros2 launch gcamp_gazebo launch_sim.launch.py gui:=true` resolves the installed
package share directory, configures the Gazebo Sim resource path, and passes the
installed `forest2_gz.sdf` path to `ros_gz_sim`. Gazebo Sim then resolves local
model assets from the package's installed `models` directory.

## Compatibility Boundary

This step intentionally does not migrate Classic-only plugins in the Prius and
sensor descriptions. It also does not start `ros_gz_bridge`. Those components
will require a later migration after the standalone world is working.

## Validation

Validation will cover:

1. The migrated world passes Gazebo's SDF validation.
2. The ROS launch description loads without requiring `gazebo_ros`.
3. A headless Gazebo Sim process loads the world without missing Classic plugin
   errors or unresolved local model resources.
4. The package builds and installs the new world and updated launch file.

