# Using voxel_3d from your code

**Author:** Siddarth Nandyala (siddarth.nandyala@utdallas.edu)

This page is for people writing another node. For how the package works inside, see [how_it_works.md](how_it_works.md).

## Which way to use it
| You are writing | Use | Why |
|---|---|---|
| a Python node that asks many questions | `VoxelClient` | keeps a local copy of the volume, so no service call per question |
| a C++ node, or a node that asks now and then | the two services | nothing to decode |
| a planner that needs one 2D grid | `/perception/voxels/grid` | a normal `OccupancyGrid` |
| something that needs heights too | `/perception/voxels/heights` | the same grid with ground, bottom, top and overhead |
| object clustering | `/perception/lidar/voxels` | one point per occupied voxel, this scan only |
| a script or test without ROS | `voxel_3d.core` | plain numpy |

## Frames and grid order
Everything is in `base_link`: **x forward, y left, z up**, in metres.

- numpy grids are indexed `[ix, iy]`: `ix` counts forward from `x_min`, `iy` counts left from `y_min`.
- ROS grids (`OccupancyGrid`, `HeightGrid`) are flat arrays with `index = row * width + column`, where `row = iy` and `column = ix`.
- The middle of a cell is at `x = x_min + (ix + 0.5) * resolution`, and the same for y.

## VoxelClient (Python)
```python
from rclpy.node import Node
from voxel_3d.ros.client import VoxelClient


class MyNode(Node):
    def __init__(self):
        super().__init__('my_node')
        self.voxels = VoxelClient(self, on_volume=self.new_volume)

    def new_volume(self, voxels):
        camera, why = voxels.camera('front')
        if camera is None:                 # CameraInfo or tf hasn't arrived yet
            self.get_logger().info(why, throttle_duration_sec=2.0)
            return
        hits = voxels.volume.pixel_to_3d([400, 200], [520, 420], camera)
        for kind, point in zip(hits.kind, hits.point):
            ...
```
Add `<exec_depend>voxel_3d</exec_depend>` to your `package.xml`.

| Argument | Meaning |
|---|---|
| `camera_info_topics` | `{name: topic}`. The four CARLA cameras by default; pass the ZED topics on the robot |
| `tf_buffer` | your node's tf buffer, if it already has one |
| `on_volume` | called with the client after every new volume |

`voxels.volume` is `None` until the first volume arrives. It's updated in place, so copy what you need to keep. `voxels.header` has the scan's stamp: compare it with your image's stamp, because the two never arrive at the same moment.

The message holds the voxels, not the settings. Don't call `flatten()` on the client's volume; read `/perception/voxels/heights` instead.

## Common tasks
### Pixel to 3D
```python
hits = volume.pixel_to_3d(u, v, camera)
good = hits.hit              # True where something was hit
hits.point[good]             # (N, 3) metres in base_link
hits.distance[good]          # metres from the camera
ix, iy = hits.voxel[good, :2].T
```
| `hits.kind` | Meaning |
|---|---|
| `Hit.GROUND` | the ray reached the ground |
| `Hit.OBSTACLE` | the ray stopped at an obstacle |
| `Hit.LEFT_VOLUME` | it left the volume. **Nothing was measured; it doesn't mean clear** |
| `Hit.MAX_DIST` | it went `max_ray_dist` without hitting anything. Same warning |

### 3D to pixel
```python
uv = camera.project(points)      # NaN where the point is behind the camera or off the image
```

### Can the camera see it?
```python
seen = volume.visibility(points, camera, margin=1.0)
```
`margin` ignores obstacles that close in front of the point, so an object doesn't hide itself. For the centre of a tracked box, pass about half its size. The answer is `VISIBLE`, `HIDDEN`, `NOT_IN_IMAGE`, or `UNKNOWN` when the point is outside the volume, such as a high traffic light.

### 2D grid to 3D
```python
from voxel_3d.core import flatten, lift

flat = flatten(volume, remembered_points)          # needs a volume made with build()
solid = lift(cells, volume, flat)                  # cells: (nx, ny) bool
road = lift(lane_cells, volume, flat, surface=True)  # things painted on the road
```
`solid.height` says how each height is known: `MEASURED`, `ASSUMED` or `OVERHEAD`.

## Services
```bash
ros2 service call /perception/voxels/pixels_to_3d navigator_msgs/srv/PixelsTo3D \
  "{camera: front, u: [400.0], v: [520.0]}"
ros2 service call /perception/voxels/project_points navigator_msgs/srv/ProjectPoints \
  "{camera: front, points: [{x: 10.0, y: 0.0, z: 0.0}]}"
```
Check `success` first; `message` says what is missing. Both answer from the newest scan, whose stamp is in `header`.

## HeightGrid
| Field | Meaning |
|---|---|
| `occupancy` | 0 free, 100 occupied, -1 unknown |
| `ground` | ground height in `base_link`, m |
| `bottom`, `top` | lowest and highest part of the obstacle, m above the ground there |
| `overhead` | lowest thing the car fits under, m above the ground there |
| `source` | 0 none, 1 seen in this scan, 2 remembered |

`bottom`, `top` and `overhead` are NaN where there is nothing.

## Mistakes to avoid
- **Treating "no hit" as clear.** It means nothing was measured.
- **Clustering remembered points.** The tracker would see ghosts. `/perception/lidar/voxels` has this scan only.
- **Hard-coding camera poses.** Use `VoxelClient.camera()`, which reads `CameraInfo` and tf.
- **Passing distorted images' pixels.** The camera model is a plain pinhole, so use rectified images.
- **Using the car's settings on the robot.** `config/robot.yaml` has its own clearance and body size.
