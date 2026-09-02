# Forest3 Gazebo Sim Migration Design

## Goal

Add the standalone `forest3` environment to the Gazebo Sim launcher while
keeping `forest2` as the default world. This phase remains limited to rendering
the environments without a vehicle, ROS bridges, sensors, control, or
navigation.

## World Migration

Preserve `worlds/forest3.world` as the Gazebo Classic source and create
`worlds/forest3_gz.sdf` for Gazebo Sim. The migrated copy will:

- remove both MRS Gazebo Classic world plugins;
- remove the exported Classic `<state>` snapshot;
- replace the `Gazebo.material` grass script with native ambient and diffuse
  colors;
- retain the terrain, lighting, camera pose, and tree placement;
- reuse the packaged `models/tree_7` asset introduced by the forest2 migration.

## Launch Interface

`launch/launch_sim.launch.py` will declare a `world` argument with a default of
`forest2`. It will accept exactly `forest2` and `forest3`, map those names to
`forest2_gz.sdf` and `forest3_gz.sdf`, and raise a clear launch error for any
other value. The existing `gui` behavior and `GZ_SIM_RESOURCE_PATH` setup remain
unchanged.

Examples:

```bash
ros2 launch gcamp_gazebo launch_sim.launch.py gui:=true
ros2 launch gcamp_gazebo launch_sim.launch.py world:=forest3 gui:=true
ros2 launch gcamp_gazebo launch_sim.launch.py world:=forest3 gui:=false
```

## Validation

Tests will verify both migrated worlds share the Gazebo Sim compatibility
contract, the launcher maps both accepted names and rejects unsupported names,
and `forest2` remains the default. Completion requires SDFormat validation,
package build and installation checks, and a headless runtime smoke test of
`forest3` without Classic plugin, material, or resource errors.
