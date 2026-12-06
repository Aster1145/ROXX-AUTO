# roxx_rtabmap — 3D landmark map and appearance loop closure

This package is **configuration only**; it runs the upstream `rtabmap_ros` node with the
parameters in `config/rtabmap_3d.yaml`. There is no source in `src/` on purpose: the value
here is the configuration and the reasoning behind it, not a reimplementation.

## What it is for

Cartographer answers "where are the walls", and that is what the 220-point mapping
criterion scores. It cannot answer "have I been in this room before": the arena's rooms are
2x2 m with one door each, and from a 2D scan two of them are geometrically identical. If the
drone re-enters a room it has already mapped, Cartographer has no way to know, and the grid
slowly shears relative to the ArUco origin — which shows up as survivors landing in the
wrong cell *late in the sortie*, the most confusing possible symptom.

RTAB-Map closes loops on appearance (bag of visual words over BRIEF descriptors) with a
geometric verification step, so it recognises the room and pulls the graph back.

## Interface

| direction | topic | type |
|---|---|---|
| in | `/roxx/oakd/rgb` | `sensor_msgs/Image` |
| in | `/roxx/oakd/rgbd` | `rtabmap_msgs/RGBDImage` |
| in | `/roxx/odometry/filtered` | `nav_msgs/Odometry` |
| out | `/roxx/rtabmap/cloud` | `sensor_msgs/PointCloud2` (voxelised, 10 cm) |
| out | `/roxx/rtabmap/odom_correction` | `nav_msgs/Odometry` (consumed by GTSAM) |

## What is disabled, and why

- `grid_2d`, `grid_map`, `grid_depth` are all **false**. Two publishers of `/map` is the
  same class of bug as two publishers of `map->odom`: consumers pick whichever arrived
  last, and both are "right".
- Its own odometry: VIO is the front end (`roxx_vio`); this is a back end.
- `Rtabmap/TimeThr: 0` so a loop is never forced on a timer. In a symmetric maze, a
  forced loop closure is a weld between two different corridors, and no later optimisation
  undoes it.

## Launch

```bash
ros2 launch roxx_bringup full_mission.launch.py rtabmap:=true
```
