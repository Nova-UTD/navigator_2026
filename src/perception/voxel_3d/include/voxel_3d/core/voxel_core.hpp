// Voxel volume and ray tracer. Plain C++: no ROS here.
#pragma once
#include <cstdint>
#include <vector>

namespace voxel_3d {

struct GridSpec {
  int32_t nx, ny, nz;
  double res, x0, y0, z0;  // metres; (x0, y0, z0) is the low corner, base_link
};

enum VoxelState : uint8_t { UNKNOWN = 0, FREE = 1, OCCUPIED = 2,
                            INFERRED = 3 };  // in a small gap between two LiDAR hits
// NO_HIT_* never means "clear": it means nothing was measured along the ray.
enum HitKind : int32_t { NO_HIT_LEFT_VOLUME = 0, NO_HIT_MAX_DIST = 1, HIT_GROUND = 2, HIT_OBSTACLE = 3 };

// Real point heights are kept per voxel, so height checks are not rounded to the voxel size.
struct Voxel {
  int32_t index, count;
  double sx, sy, sz;
  float lo[3], hi[3];  // the box the points fill
};

class Volume {
 public:
  explicit Volume(const GridSpec& spec);
  // Replaces the previous frame. Points are N x 3, base_link.
  void build(const float* ground, int64_t n_ground, const float* obstacles, int64_t n_obstacles,
             const double* lidar_origin, double default_ground, double min_height,
             double gap_angle, int max_gap);
  // Restores a volume received from another node, with 6 bytes of `boxes` per occupied voxel in
  // index order (none = whole voxels). flatten() isn't available on it.
  void load(const uint8_t* new_state, const float* new_ground, const uint8_t* measured,
            const uint8_t* new_boxes, int64_t n_boxes);
  int32_t raytrace(const double* origin, const double* dir, double max_dist, double* point,
                   double* dist, int32_t* voxel) const;
  void flatten(double low, double high, double free_below, const float* remembered,
               int64_t n_remembered, int8_t* grid, float* bottom, float* top, float* overhead,
               uint8_t* source) const;
  double groundAt(double x, double y) const;  // bilinear between cell centres

  GridSpec g;
  std::vector<uint8_t> state;            // [ix][iy][iz]
  std::vector<float> ground;             // [ix][iy], metres
  // Part of each occupied voxel that is filled: low corner then high corner, in 1/255 voxel.
  // Only valid where state is OCCUPIED. Without it, a ray passing next to something would hit the
  // empty corner of its voxel, which for a person 1 m away covers 10 degrees.
  std::vector<uint8_t> box;
  std::vector<uint8_t> ground_measured;  // [ix][iy], 1 = LiDAR saw the ground here
  std::vector<Voxel> voxels;             // occupied voxels only

 private:
  int64_t column(int ix, int iy) const { return int64_t(ix) * g.ny + iy; }
  int64_t index(int ix, int iy, int iz) const { return column(ix, iy) * g.nz + iz; }
  bool locate(const float* p, int& ix, int& iy, int& iz) const;
  void fitBoxes(const double* origin, double angle);
  std::vector<uint8_t> takeFloor(const float* pts, int64_t n, double min_height);
  void updateGroundMax();
  void fillGround(double default_ground);
  void fillGaps(const double* origin, double angle, int max_gap);
  void carve(const float* pts, int64_t n, const double* origin);
  template <class F>
  bool traverse(const double* o, const double* d, double tmax, F&& visit) const;

  std::vector<float> ground_max_;  // highest ground in the 3x3 cells around each cell
  std::vector<int32_t> slot_;
  std::vector<uint8_t> ray_done_;
};

}  // namespace voxel_3d
