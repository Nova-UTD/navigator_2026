# lidar_localization

Finds the car on a prebuilt LiDAR map, and builds and scores those maps.

Ported from Aaroh's `feature/kiss-icp-localization` on the old Navigator repo (itself a revival of
Ragib Arnab's PR #477). The localization logic is his, unchanged in behaviour. What's new here is the
package layout, sim/car settings files, a ground-truth map mode and a scorer.

This is PR 1 of lidar localization. It runs **alongside** the stack: it publishes its own topic and no tf,
and nothing reads it yet. PR 2 matches against the map on every scan, and PR 3 adds the EKF that
`ego_state` will read.

## How it works

Two steps: build a map of a place once (offline), then find the car on it while driving (live).

**Building a map** (`build_map`, offline, from a recorded bag):
1. Each scan is placed by a pose, from KISS-ICP (`slam` mode) or CARLA's true pose (`ground_truth` mode).
2. Scans pile up into **local maps** ("chunks"). A chunk closes once the car is more than
   `local_map_range_m` (60 m) from where it started.
3. `slam` only: MapClosures looks for places driven twice (loop closures), and a g2o pose graph bends
   the chunk positions so the loops line up.

**Localizing** (the node, every scan):
1. KISS-ICP updates the car's motion from the new scan.
2. The scan is added to the current chunk, cut exactly like the map's chunks.
3. When the chunk closes (every ~60 m), MapClosures asks "which stored chunk is this?". On a match,
   Open3D ICP refines it, and that gives the car's pose on the map.
4. Between matches, the pose is the last match plus KISS-ICP's motion since then.

There is no pose for the first ~60–70 m, until the first match, and the pose jumps a little at each match.

## Topics

| | Topic | Type | Notes |
|---|---|---|---|
| In | `input_topic` (`/carla/hero/lidar` in CARLA) | `sensor_msgs/PointCloud2` | **Raw** LiDAR, not the ground filter's output |
| In | tf `vehicle_frame` ← the cloud's `frame_id` | | Where the LiDAR is mounted on the car |
| In | `world_info_topic` (CARLA only) | `carla_msgs/CarlaWorldInfo` | Which town is loaded; a map for another town is refused |
| Out | `/localization/lidar_pose` | `geometry_msgs/PoseWithCovarianceStamped` | The car's pose in `map_frame`, one per scan once localized, stamped with the scan's time. The covariance is fixed (from settings) until PR 2 |
| Out | `/localization/lidar_pose/viz` | `visualization_msgs/MarkerArray` | The pose (arrow) and a trail of recent poses |
| Out | `/localization/global_map` | `sensor_msgs/PointCloud2`, latched | The loaded map, for RViz only (`publish_map`) |
| Out | `/system/heartbeat` | `diagnostic_msgs/DiagnosticStatus` | 1 Hz. WARN while waiting for the first match, OK when localized, ERROR if the map can't be used. Values: scans, matches, dropped scans, **missed scans** (never arrived), time per scan |
| Out | `/localization/debug/*` | clouds, markers, JSON strings | Only with `publish_debug` (the experiments turn it on): the scan placed by the estimate, KISS-ICP's local map, the chunk being built, the matched chunk, KISS-ICP's own trail, per-scan timing and per-match details |

**Every scan matters.** KISS-ICP predicts each scan's motion from the previous step, so a few scans
missing in a row can make it diverge. The lidar subscription's reliability is a setting
(`input_reliability`) and must match the publisher: the CARLA bridge is reliable, and best-effort
lost 13–29% of CARLA's ~1 MB scans in a test. The node counts missed scans and warns.

## Sim and car

The node never checks whether it's in CARLA or on 1811. The difference is only the settings file:

| | `config/params.carla.yaml` | `config/params.1811.yaml` |
|---|---|---|
| `input_topic` | `/carla/hero/lidar` | `/ouster/points` (not checked on the car yet) |
| `vehicle_frame` | `hero` | `base_link` |
| Where the inputs come from | the `carla_interface` bridge (`ros2 launch launch.carla_interface.py`) | the Ouster driver |
| LiDAR mounting | tf `hero → hero/lidar`, published by the `carla_interface` bridge | tf from 1811's URDF (needed) |
| `use_sim_time` | true | false |
| `world_info_topic` | `/carla/world_info` | `""` |

All localization numbers are the same in both files (a test checks this).

## Settings

Every number is in `config/params.*.yaml` with its unit and a comment. The node, `build_map` and
`evaluate` all read the same file. The defaults are Aaroh's values, so a first run reproduces his results.

The pose graph that builds SLAM maps weights its edges by `pose_graph_translation_stddev_m` (0.5 m) and
`pose_graph_rotation_stddev_deg` (0.6°), and pins the first chunk. Aaroh's version gave every edge the same
(identity) weight, which made 1 m of position cost the same as ~115° of rotation: the optimizer bent
headings and made a Town02 map worse than KISS-ICP alone (chunks 8–47 m off instead of ~1 m). It also
pinned nothing, so the whole map could move (it moved 41 m and turned 20°).

Settings marked **[map]** change what a map looks like: `min_range_m`, `max_range_m`, `voxel_size_m`,
`max_points_per_voxel`, `local_map_range_m`. They're saved in the map's `metadata.yaml`, and the node
refuses a map built with different values.

## Maps

```
<map_dir>/
  local_maps/000000.ply ...   each chunk's points, in the chunk's own frame
  optimized_poses.txt         one 4x4 pose per chunk (what the localizer uses)
  poses.txt                   chunk poses before pose-graph optimization
  metadata.yaml               mode, source bag, town, settings, truth alignment (for scoring)
```

This is Aaroh's format, so his maps load too: without `metadata.yaml` they load with a warning and aren't
checked. Maps are tens of MB, so **keep them out of git** (e.g. on `/storage`).

- **`ground_truth` maps** (CARLA only) are in the stack's `map` frame.
- **`slam` maps** are in their own frame, starting at the first scan of the mapping drive. Lining that up
  with the lane map is PR 4.

## Running

### 1. Record a drive (CARLA)

Start CARLA and the `carla_interface` bridge the normal way:

```bash
# host
/home/share/carla/CarlaUE4.sh -carla-rpc-port=$((2000 + ROS_DOMAIN_ID)) -RenderOffScreen
# host, then inside the bridge container
cd ~/carla_interface && docker compose run carla_bridge
ros2 launch launch.carla_interface.py
```

The bridge publishes the raw LiDAR on `/carla/hero/lidar` (frame `hero/lidar`). Drive a loop with no traffic
and record, in the navigator container:

```bash
ros2 bag record -o /bags/town02_mapping /carla/hero/lidar /tf /tf_static /clock
```

`/tf` holds CARLA's true pose (`map → hero`) and the LiDAR mount (`hero → hero/lidar`).

### 2. Build a map

```bash
ros2 run lidar_localization build_map /bags/town02_mapping /maps/town02_gt   --mode ground_truth --town Town02
ros2 run lidar_localization build_map /bags/town02_mapping /maps/town02_slam --mode slam --town Town02
```

Options: `--params` (default: the package's `params.carla.yaml`), `--lidar-topic`, `--vehicle-frame`,
`--map-frame`, `--truth-frame` (default `hero`; `""` for a bag with no ground truth).

### 3. Localize

```bash
ros2 launch lidar_localization lidar_localization.launch.py map_dir:=/maps/town02_gt              # CARLA
ros2 launch lidar_localization lidar_localization.launch.py config:=1811 map_dir:=/maps/campus    # 1811
```

In RViz, add `/localization/global_map`, `/localization/lidar_pose/viz` and a TF display (to see CARLA's
true `hero` next to the estimate).

### 4. Score

Replay a second drive through the localizer, no ROS needed:

```bash
ros2 run lidar_localization evaluate /bags/town02_drive2 --map /maps/town02_gt --out /results/town02_gt
```

Or score what the live node published (record `/localization/lidar_pose` and `/tf` together):

```bash
ros2 run lidar_localization evaluate /bags/live_run --estimate-topic /localization/lidar_pose --map /maps/town02_gt
```

It writes `summary.md` (position, cross-track, along-track and heading error; jumps; first fix; time per
scan), `per_scan.csv` and `error_plot.png`. A `slam` map is placed in the true frame with the alignment
saved when it was built (`--align fit` fits one instead).

## The experiment this PR is for

Build both maps from one mapping drive, then score a second drive (from a different start) on each:

| Map | What a large error means |
|---|---|
| `ground_truth` | The **localizer** is limited. (Check the map in RViz first: a frame mistake looks the same.) |
| `slam` | If `ground_truth` was fine: the **SLAM map** is the problem |

## Experiments in CARLA

One-command experiments that build maps of any CARLA town, localize on them and score the result
against CARLA's truth: see [experiments/README.md](experiments/README.md).

## Testing

```bash
colcon test --packages-select lidar_localization && colcon test-result --verbose
# or, from the package directory:
python3 -m pytest test
```

Unit tests cover `core/` (point-cloud reading, range filter, poses, the offline tf buffer, chunking,
map save/load and its checks, scoring) and the ROS conversions (skipped without ROS). `core/` never
imports ROS:

```bash
grep -rE "rclpy|rclcpp|_msgs" lidar_localization/core   # prints nothing
```

## Layout

```
lidar_localization/
  core/        the logic, no ROS
    config.py       settings, read from config/params.*.yaml
    backends.py     KISS-ICP / MapClosures / pose-graph settings, from ours
    cloud.py        PointCloud2 bytes -> points, range filter
    geometry.py     4x4 pose helpers
    tf_buffer.py    tf lookups from a bag (offline tools)
    chunker.py      scans -> ~60 m local maps (shared by the builder and the localizer)
    pose_graph.py   g2o pose graph (slam maps)
    map_builder.py  scans -> map (slam or ground_truth)
    map_db.py       save/load maps, metadata checks
    localizer.py    scan -> pose (the live logic)
    scoring.py      estimate vs truth -> errors
  ros/         the ROS wrapper, no decisions
    node.py · convert.py · viz.py
  tools/       offline tools
    build_map.py · evaluate.py · bag_io.py
```

## Known limitations (to be fixed in later PRs)

- A pose only every ~60 m of driving, with KISS-ICP in between: drift builds up and the pose jumps at
  each match → **PR 2** (match on every scan).
- The covariance is a fixed value → **PR 2**.
- No speed, IMU or tf output → **PR 3** (EKF).
- If KISS-ICP misjudges a sharp change in turning (5 Hz scans in CARLA, ~11° per scan), it can keep a
  phantom turn for a few scans; a SLAM map built across that has a bad chunk there. The experiments' test
  car now turns like a real one, which avoids it; on the real car, fusing the IMU (PR 3) is the fix.
- No check that a map match is plausible: a wrong match is accepted → **PR 2** (tracking).
- Chunks the car builds while driving are added to MapClosures' database, so memory grows on long drives.
- The last partial chunk of a mapping drive isn't saved, so the end of a mapped route isn't covered.
- Thread contention on big machines: on a 64-core machine, running with `OMP_NUM_THREADS=8` cut the
  mean time per scan from ~49 ms to ~15 ms on the same drive. Worth checking on the car's computer.
