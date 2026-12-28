# voxel_3d

**Status:** the core and the ROS node work, tested live in CARLA and on short real recordings. Not yet driven with on the car. Spec: [#12](https://github.com/Nova-UTD/navigator_2026/issues/12).

Builds a 3D voxel volume around the car from each LiDAR frame, and converts between camera pixels, 3D points (`base_link`) and the top-down grid. Because it keeps height, a branch 3.4 m over the road doesn't block it, but one at 1.9 m does.

## Run it
```bash
ros2 launch voxel_3d voxel_3d.launch.py    # CARLA; also part of launches/launch.carla.py
ros2 launch voxel_3d robot.launch.py       # Ouster + ZED robot; use_sim_time:=true for a bag
```

| Direction | Name | Type |
|---|---|---|
| in | `/perception/lidar/{ground,nonground,overhead}` | `PointCloud2`, from `lidar_ground_filter` |
| in | camera info topics, tf | see `config/` |
| out | `/perception/voxels/grid` | `OccupancyGrid`, without things the car fits under |
| out | `/perception/voxels/heights` | `HeightGrid`, the grid plus heights and what is remembered |
| out | `/perception/voxels/volume` | `VoxelVolume`, the full 3D volume |
| out | `/perception/lidar/voxels` | `PointCloud2`, one point per voxel, for clustering |
| out | `/perception/voxels/viz`, `/system/heartbeat` | RViz markers, status |
| service | `/perception/voxels/pixels_to_3d` | `PixelsTo3D` |
| service | `/perception/voxels/project_points` | `ProjectPoints` |

## Use it from another node
In Python, `VoxelClient` keeps a local copy, so there is no service call per question:
```python
from voxel_3d.ros.client import VoxelClient

self.voxels = VoxelClient(self)               # in __init__
camera, why = self.voxels.camera('front')     # None and the reason until tf and CameraInfo arrive
hits = self.voxels.volume.pixel_to_3d(u, v, camera)
```
From C++, use the topics or the two services.

## Use the core without ROS
```python
from voxel_3d.core import Camera, Config, VoxelMemory, VoxelVolume, flatten, lift

volume, memory = VoxelVolume(cfg), VoxelMemory(cfg)
volume.build(ground_points, nonground_points, lidar_origin, stamp)   # every LiDAR frame
memory.update(volume, world_from_base, now)

hits = volume.pixel_to_3d(u, v, camera)       # pixel -> 3D point; check hits.kind
uv = camera.project(points)                   # 3D -> pixel, NaN if not in view
seen = volume.visibility(points, camera)      # VISIBLE, HIDDEN, UNKNOWN, NOT_IN_IMAGE

points, age = memory.remembered(world_from_base, now)
flat = flatten(volume, points)                # 3D -> 2D grid with heights
solid = lift(cells, volume, flat)             # 2D grid -> 3D, saying how each height is known
```
Grids are indexed `[ix, iy]` (forward, left). `flat.occupancy_grid_data()` gives `nav_msgs/OccupancyGrid` order.

## Rules for callers
- **No hit doesn't mean clear.** `LEFT_VOLUME` and `MAX_DIST` mean nothing was measured.
- **Cluster `volume.thinned_cloud()` only**, never remembered points, or the tracker will see ghosts.
- **`visibility` uses the current frame only.** Points outside the volume, such as high traffic lights, come back `UNKNOWN`.
- **`flat.overhead` needs the points above 2.5 m.** `lidar_ground_filter` sends them on `/perception/lidar/overhead`.
- **Get camera poses from tf and intrinsics from `CameraInfo`.** The numbers in `test/scene.py` are for tests.

## Limits
- Things lower than `obstacle_min_height` (15 cm) count as ground.
- Set `clearance_height` and, on the robot, `body` to the real vehicle. Too small a body and the robot sees its own front as an obstacle.
- Ground between LiDAR rings is interpolated, and past the last ring it follows the overall slope. `ground_measured` says which cells were really seen.
- Far away the LiDAR is sparse, so many obstacle pixels get no answer (see Results). Small gaps between hits are closed for ray tracing only.
- People and objects right next to the car can be partly below the LiDAR's view.
- Obstacle hits stop at the part of the voxel the points fill, typically 10 to 15 cm from the truth. Ground hits are exact for the estimated ground.
- Memory is only as good as the pose it's given. Call `memory.clear()` if the pose jumps.

## Settings
`config/params.yaml`, each with its unit and what it's for.

## Test and measure
```bash
python3 -m pytest test        # no ROS needed; compiles the core if it isn't installed
python3 tools/benchmark.py
```

## Results
CARLA, Town02, 179 m, 45 cars, 39 pedestrians, 67 frames, against CARLA's depth camera up to 40 m:

| Pixels on | Within 0.35 m | Median error | No answer |
|---|---|---|---|
| road | 96.1% (flat-road method: 74.6%) | under 1 cm | 0% |
| obstacles the LiDAR hit, under 20 m | 75.7% | 14 cm | 10.8% |
| all obstacles | 50.6% | 15 cm | 35.1% |

About 21% of obstacle pixels are surfaces the LiDAR passed through, such as some CARLA doors and windows. All 141 sightings of cars and pedestrians were in the grid. `carla_interface` cuts out every LiDAR point within 3 m of the car, so a bumper that close is partly missing.

Real robot. 10% of the measurements were held out and predicted from camera pixels:

| Bag | Sensor | Ground within 0.35 m | Obstacles within 0.35 m | Obstacles under 5 m |
|---|---|---|---|---|
| ECSW_trip1_nov11 (59 frames) | 4 ZED depth clouds | 89.8% | 81.8% | 91.3% |
| ECSW_trip2_nov11 (334 frames) | 4 ZED depth clouds | 92.4% | 77.5% | 85.7% |
| Nov13_6 (27 scans) | Ouster LiDAR | 94.7% | 93.0% | 99.8% |
| LibraryTripNov13 (22 scans) | Ouster LiDAR | 80.7% | 86.2% | 87.2% |

This checks the conversion against the same sensor, not an independent truth. From 10 to 20 m, obstacles in the ZED trips are only 40% within 0.35 m. The ZED clouds are up to 0.7 s apart and have no odometry, so memory was off there. The robot was almost still in the two LiDAR bags, which are cut-off copies.

The node takes 33 to 60 ms per frame on the lab machine, against 100 ms between scans.

`tools/demo/` has the scripts that recorded, scored and drew these runs. A recording is about 4 MB per CARLA frame, so delete it after rendering.
