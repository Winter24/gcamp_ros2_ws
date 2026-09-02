# Gazebo Sim Forest Performance Design

## Goal

Reduce interaction lag in `forest2` and `forest3` without changing the trees'
visual appearance, robot interfaces, or sensor configuration.

## Tree collision geometry

Every tree keeps its existing visual mesh. Each collision mesh is replaced by
a vertical cylinder representing the trunk:

- radius: `0.45 m`
- length: `8.6 m`
- center height: `4.3 m` above the model origin

The cylinder pose accounts for the imported tree model's existing 90-degree
roll so that its axis is vertical in world coordinates. This intentionally
does not collide with branches or foliage. It substantially reduces collision
complexity while preserving navigation obstacles at each trunk.

The packaged `models/tree_7/model.sdf` and every inline tree in both converted
world files use the same primitive collision representation.

## Physics rate

Both worlds use:

- `max_step_size`: `0.01` seconds
- `real_time_update_rate`: `100` Hz
- `real_time_factor`: `1`

The paired step size and update rate preserve a target real-time factor of
one while reducing physics iterations from 250 to 100 per simulated second.

## Compatibility

No ROS topics, frames, launch arguments, controller settings, camera settings,
IMU settings, or VLP-16 settings change. `forest2` remains the default world.

## Verification

Automated tests verify that:

- both worlds use the approved physics settings;
- tree collisions are cylinders with radius `0.45` and length `8.6`;
- tree collision elements no longer contain mesh geometry;
- tree visual elements still contain the original mesh;
- both SDF worlds remain valid.

A focused build and the existing Gazebo Sim migration tests must pass after
the change.
