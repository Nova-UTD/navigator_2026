# Testing voxel_3d

**Author:** Siddarth Nandyala (siddarth.nandyala@utdallas.edu)

## Unit tests
From `src/perception/voxel_3d`, without ROS (needs numpy, pytest, PyYAML and a C++ compiler):
```bash
python3 -m pytest test
```
In the Navigator container, which also runs the ROS tests:
```bash
colcon build --packages-up-to voxel_3d && source install/setup.bash
colcon test --packages-select voxel_3d && colcon test-result --verbose
```

| File | Checks |
|---|---|
| `test/test_voxel_3d.py` | the core: round trips to 40 m, slopes, ray tracing against a brute-force version, visibility, overhead branches, floor beside walls, memory, bad input |
| `test/test_ros.py` | message conversions, and the running node from LiDAR to services |
| `test/scene.py` | the simulated road, boxes, LiDAR and cameras the tests use |

## Speed
```bash
python3 tools/benchmark.py
```
On an Apple laptop:

| Step | Time | Target in #12 |
|---|---|---|
| build the volume | 17.8 ms | under 20 ms |
| 10,000 rays | 11.4 ms | under 10 ms |
| memory update | 1.7 ms | |
| flatten | 1.0 ms | |

The whole node, including reading and publishing messages, took 33 to 60 ms per scan on the lab machine. Scans are 100 ms apart.

## Look at it in RViz
Set the fixed frame to `base_link` and add `/perception/voxels/viz` (MarkerArray), `/perception/voxels/grid` (Map) and `/lidar` (PointCloud2).

| Colour | Meaning |
|---|---|
| green to red | obstacle, low to high |
| blue | overhead, the car fits under |
| see-through purple | remembered, not seen in this scan |

## Test drives
The scripts in `tools/demo/` recorded, scored and drew the results in the [README](../README.md#results). They expect the lab machine's folders and containers, so read the top of each one first.

| Script | Does |
|---|---|
| `run_carla.sh <seconds> <name>` | drives in CARLA with traffic and records |
| `run_bag.sh <bag> <name>` | plays an Ouster LiDAR bag and records |
| `run_zed_trip.sh <bag> <name>` | plays a bag that only has ZED depth clouds |
| `evaluate_carla.py <run> <step>` | scores every `<step>`th frame against CARLA's depth camera |
| `evaluate_bag.py <run>` | scores a robot run on measurements that were held out |
| `render.py carla\|robot\|trip <out.mp4> <cards.json> <run>...` | draws the video |

A recording is about 4 MB per CARLA frame. Delete it after rendering, and never commit recordings or videos.

### How the scores are made
- **CARLA:** each pixel is converted to 3D and compared with CARLA's depth camera, up to 40 m. "Within 0.35 m" is the share of pixels that close to the truth. Pixels with no answer count as wrong.
- **Robot:** nothing gives the truth there. 10% of the measurements are kept out, the volume is built from the rest, and the kept ones are predicted from camera pixels. This checks the conversion, not the sensor.
