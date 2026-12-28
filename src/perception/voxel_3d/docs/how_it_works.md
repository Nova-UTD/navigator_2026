# How voxel_3d works

**Author:** Siddarth Nandyala (siddarth.nandyala@utdallas.edu)

This page is for people changing the package. To only use it, read [using_voxel_3d.md](using_voxel_3d.md).

## The problem
The old stack turned a camera pixel into a place on the map by assuming the world is a flat, empty road. Two things go wrong:

- A pixel on a pedestrian is placed on the road far behind them.
- Everything above the car is pressed flat into the grid, so a high tree branch looks like a wall and the car stops or goes around.

`voxel_3d` keeps the height. It fills a box of small cubes (voxels) from the LiDAR and follows each camera ray through them until it meets something.

## The volume
300 x 300 x 40 voxels of 0.2 m: 20 m behind the car to 40 m ahead, 30 m to each side, 2 m below to 6 m above `base_link`. Each voxel is one of:

| State | Meaning |
|---|---|
| `UNKNOWN` | nothing has measured it |
| `FREE` | a LiDAR ray passed through |
| `OCCUPIED` | a LiDAR point is in it |
| `INFERRED` | in a small gap between two hits. Rays stop here, but the grid and memory ignore it |

## What happens for each scan
```mermaid
flowchart TD
  A["/lidar"] --> B["lidar_ground_filter"]
  B -->|ground| C["Ground height per column"]
  B -->|nonground + overhead| D["Take floor points back as ground"]
  C --> D --> E["Mark occupied voxels"] --> F["Carve free space along each LiDAR ray"]
  F --> G["Close small gaps, fit a box in each voxel"]
  G --> H["Memory: add, age, forget"] --> I["Flatten to the top-down grid"]
  G --> J["Ray tracing: pixels and visibility"]
```
`core/pipeline.py` runs this order. The heavy steps are in `src/core/voxel_core.cpp`.

### 1. Ground height (`fillGround`)
Each column's ground is the average of the ground points in it. LiDAR rings leave gaps of several metres, so empty columns are interpolated between the measured ones on either side. Past the last ring, the ground continues at the overall slope of the road, limited to 20%. `ground_measured` records which columns were really seen.

### 2. Floor points (`takeFloor`)
`lidar_ground_filter` works in 0.4 m cells. If a cell contains the foot of a wall, the floor beside the wall comes out as an obstacle too. These rules take it back:

- A point within `obstacle_min_height` (15 cm) of the ground is floor.
- If something in the same column carries on upwards, only points within a third of that (5 cm) are floor, so a real object keeps its foot.

### 3. Free space (`carve`)
Every voxel between the LiDAR and a hit is marked free. Only one ray per end voxel is followed, which keeps this cheap.

### 4. Gaps and boxes (`fillGaps`, `fitBoxes`)
- **Gaps:** far away, neighbouring beams hit voxels that don't touch, and a camera ray would slip between them. Two hits no further apart than the beams at that range are joined, unless something shows the space between them is free.
- **Boxes:** a person 1 m away fills only part of a voxel. Each occupied voxel stores which part its points fill, so rays can pass through the empty corner.

### 5. Memory (`core/memory.py`)
Occupied voxels are kept as a sparse list fixed to the world, so the cost depends on how much is remembered and not on the size of the area. A remembered voxel goes away when:

- it hasn't been seen for `memory_s` (2 s), or
- LiDAR rays passed through its place in `clear_after_misses` (3) frames, or
- the pose jumps or time goes backwards, which clears everything.

Moving objects belong to the tracker. Here they're erased as soon as rays pass through where they were. Without a pose, the node carries on without memory.

### 6. Flatten (`flatten`)
Heights are measured from the ground **in that cell**, so this works on slopes:

| Height above the ground | Result |
|---|---|
| under `obstacle_min_height` | ground |
| up to `clearance_height` | the cell is occupied |
| above `clearance_height` | goes in `overhead`; the cell stays drivable |

A cell is free only if the LiDAR saw its ground, or a ray passed below `free_max_height`. A ray passing high over a cell says nothing about it. What is seen now replaces what is remembered.

## Ray tracing
`traverse` is the Amanatides and Woo method: step from voxel to voxel in the order the ray crosses them. In each voxel it looks for:

- **An obstacle:** where the ray enters the filled box.
- **The ground:** the exact point where the ray crosses the ground surface. Stopping at a 0.2 m thick ground voxel instead would put far hits about a metre too close.

The nearer of the two wins.

## Code layout
| Path | What's there |
|---|---|
| `src/core/voxel_core.cpp` | the volume and ray tracer in C++, with a C interface |
| `voxel_3d/core/_native.py` | loads the C++ library with `ctypes` |
| `voxel_3d/core/volume.py` | `VoxelVolume`: build, ray trace, visibility |
| `voxel_3d/core/camera.py` | `Camera`: pixel to ray, point to pixel |
| `voxel_3d/core/memory.py` | `VoxelMemory` |
| `voxel_3d/core/grids.py` | `flatten` and `lift` |
| `voxel_3d/core/pipeline.py` | everything for one scan, in order |
| `voxel_3d/core/config.py` | settings, checked against `params.yaml` by a test |
| `voxel_3d/ros/node.py` | topics, services and the heartbeat |
| `voxel_3d/ros/client.py` | `VoxelClient` for other nodes |
| `voxel_3d/ros/cameras.py` | cameras from `CameraInfo` and tf |
| `voxel_3d/ros/convert.py` | ROS messages to numpy and back |
| `voxel_3d/ros/cloud_to_base.py` | robot only: moves the LiDAR cloud to `base_link` and cuts out the robot's body |

`core/` never imports ROS, and a test checks it.

## Changing it
- **A new setting:** add it to `config/params.yaml` with its unit, and to `Config` with the same default.
- **A new C++ function:** add it to the class, to the `extern "C"` block, and to `_native.py`.
- **A new output:** convert it in `convert.py` and publish it in `node.py`. Skip the work when nobody is subscribed if it's large.
- **Then:** run the tests and the benchmark. See [testing.md](testing.md).
