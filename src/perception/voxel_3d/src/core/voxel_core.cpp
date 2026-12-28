/*
 * Package:   voxel_3d
 * Filename:  voxel_core.cpp
 * Author:    Siddarth Nandyala
 * Email:     siddarth.nandyala@utdallas.edu
 * Copyright: 2026, Nova UTD
 * License:   MIT License
 */

#include "voxel_3d/core/voxel_core.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace voxel_3d {
namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
}

Volume::Volume(const GridSpec& spec)
    : g(spec),
      state(size_t(spec.nx) * spec.ny * spec.nz, UNKNOWN),
      ground(size_t(spec.nx) * spec.ny, 0.f),
      box(state.size() * 6, 0),
      ground_measured(size_t(spec.nx) * spec.ny, 0),
      ground_max_(ground.size(), 0.f),
      slot_(state.size(), -1),
      ray_done_(state.size(), 0) {}

bool Volume::locate(const float* p, int& ix, int& iy, int& iz) const {
  const double fx = std::floor((p[0] - g.x0) / g.res);
  const double fy = std::floor((p[1] - g.y0) / g.res);
  const double fz = std::floor((p[2] - g.z0) / g.res);
  // Written so that NaN fails.
  if (!(fx >= 0 && fx < g.nx && fy >= 0 && fy < g.ny && fz >= 0 && fz < g.nz)) return false;
  ix = int(fx); iy = int(fy); iz = int(fz);
  return true;
}

// Amanatides & Woo. visit(ix, iy, iz, t_in, t_out) returns true to stop.
// Returns true if stopped by visit or by tmax, false if the ray left the volume.
template <class F>
bool Volume::traverse(const double* o, const double* d, double tmax, F&& visit) const {
  const double lo[3] = {g.x0, g.y0, g.z0};
  const int n[3] = {g.nx, g.ny, g.nz};
  double t = 0, t_exit = kInf;
  for (int k = 0; k < 3; ++k) {
    const double hi = lo[k] + n[k] * g.res;
    if (std::abs(d[k]) < 1e-12) {
      if (o[k] < lo[k] || o[k] >= hi) return false;
      continue;
    }
    double a = (lo[k] - o[k]) / d[k], b = (hi - o[k]) / d[k];
    if (a > b) std::swap(a, b);
    t = std::max(t, a);
    t_exit = std::min(t_exit, b);
  }
  if (t >= t_exit) return false;
  int i[3], step[3];
  double next[3], delta[3];
  for (int k = 0; k < 3; ++k) {
    i[k] = std::clamp(int(std::floor((o[k] + t * d[k] - lo[k]) / g.res)), 0, n[k] - 1);
    step[k] = d[k] > 0 ? 1 : -1;
    if (std::abs(d[k]) < 1e-12) { next[k] = delta[k] = kInf; continue; }
    next[k] = (lo[k] + (i[k] + (d[k] > 0)) * g.res - o[k]) / d[k];
    delta[k] = g.res / std::abs(d[k]);
  }
  // Separate variables, not arrays, so the loop runs in registers.
  int x = i[0], y = i[1], z = i[2];
  double nx = next[0], ny = next[1], nz = next[2];
  while (true) {
    const bool ax = nx < ny && nx < nz, ay = !ax && ny < nz, az = !ax && !ay;
    const double t_out = ax ? nx : (ay ? ny : nz);
    if (visit(x, y, z, t, std::min(t_out, tmax))) return true;
    if (t_out >= tmax) return true;
    t = std::max(t, t_out);
    x = ax ? x + step[0] : x;
    y = ay ? y + step[1] : y;
    z = az ? z + step[2] : z;
    if (unsigned(x) >= unsigned(n[0]) || unsigned(y) >= unsigned(n[1]) ||
        unsigned(z) >= unsigned(n[2])) return false;
    nx = ax ? nx + delta[0] : nx;
    ny = ay ? ny + delta[1] : ny;
    nz = az ? nz + delta[2] : nz;
  }
}

void Volume::updateGroundMax() {
  for (int x = 0; x < g.nx; ++x)
    for (int y = 0; y < g.ny; ++y) {
      float hi = -1e9f;
      for (int a = std::max(0, x - 1); a <= std::min(g.nx - 1, x + 1); ++a)
        for (int b = std::max(0, y - 1); b <= std::min(g.ny - 1, y + 1); ++b)
          hi = std::max(hi, ground[column(a, b)]);
      ground_max_[column(x, y)] = hi;
    }
}

void Volume::load(const uint8_t* new_state, const float* new_ground, const uint8_t* measured,
                  const uint8_t* new_boxes, int64_t n_boxes) {
  for (const Voxel& v : voxels) slot_[v.index] = -1;
  voxels.clear();
  std::copy(new_state, new_state + state.size(), state.begin());
  std::copy(new_ground, new_ground + ground.size(), ground.begin());
  std::copy(measured, measured + ground.size(), ground_measured.begin());
  int64_t k = 0;
  for (size_t i = 0; i < state.size(); ++i) {
    if (state[i] != OCCUPIED) continue;
    for (int a = 0; a < 6; ++a)
      box[6 * i + a] = k < n_boxes ? new_boxes[6 * k + a] : (a < 3 ? 0 : 255);
    ++k;
  }
  updateGroundMax();
}

void Volume::build(const float* gp, int64_t ng, const float* op, int64_t no, const double* origin,
                   double default_ground, double min_height, double gap_angle, int max_gap) {
  for (const Voxel& v : voxels) slot_[v.index] = -1;
  voxels.clear();
  std::fill(state.begin(), state.end(), uint8_t(UNKNOWN));
  std::fill(ray_done_.begin(), ray_done_.end(), uint8_t(0));

  std::vector<double> sum(ground.size(), 0.0);
  std::vector<int32_t> count(ground.size(), 0);
  int ix, iy, iz;
  for (int64_t k = 0; k < ng; ++k) {
    if (!locate(gp + 3 * k, ix, iy, iz)) continue;
    sum[column(ix, iy)] += gp[3 * k + 2];
    ++count[column(ix, iy)];
  }
  for (size_t c = 0; c < ground.size(); ++c) {
    ground_measured[c] = count[c] > 0;
    ground[c] = count[c] ? float(sum[c] / count[c]) : 0.f;
  }
  fillGround(default_ground);
  const std::vector<uint8_t> is_floor = takeFloor(op, no, min_height);
  updateGroundMax();

  for (int64_t k = 0; k < no; ++k) {
    const float* p = op + 3 * k;
    if (is_floor[k] || !locate(p, ix, iy, iz)) continue;
    const int64_t idx = index(ix, iy, iz);
    if (slot_[idx] < 0) {
      slot_[idx] = int32_t(voxels.size());
      voxels.push_back({int32_t(idx), 0, 0, 0, 0, {p[0], p[1], p[2]}, {p[0], p[1], p[2]}});
      state[idx] = OCCUPIED;
    }
    Voxel& v = voxels[slot_[idx]];
    ++v.count;
    v.sx += p[0]; v.sy += p[1]; v.sz += p[2];
    for (int a = 0; a < 3; ++a) {
      v.lo[a] = std::min(v.lo[a], p[a]);
      v.hi[a] = std::max(v.hi[a], p[a]);
    }
  }
  carve(gp, ng, origin);
  carve(op, no, origin);
  fillGaps(origin, gap_angle, max_gap);
  fitBoxes(origin, gap_angle);
}

// The ground filter works in 0.4 m cells, so a cell with the foot of a wall in it sends the floor
// beside the wall as obstacle too. Points at floor height are taken back as ground. If something
// in the same column goes on upwards from there, only the ones right at the floor are, so that it
// keeps its foot. Returns 1 for each point taken back.
std::vector<uint8_t> Volume::takeFloor(const float* pts, int64_t n, double min_height) {
  std::vector<uint8_t> floor(n, 0), rises(ground.size(), 0);
  std::vector<double> sum(ground.size(), 0.0);
  std::vector<int32_t> count(ground.size(), 0);
  int ix, iy, iz;
  for (int64_t k = 0; k < n; ++k) {
    if (!locate(pts + 3 * k, ix, iy, iz)) continue;
    const int64_t c = column(ix, iy);
    const double h = pts[3 * k + 2] - ground[c];
    if (std::abs(h) < min_height) floor[k] = 1;
    else if (h > 0 && h < min_height + 2 * g.res) rises[c] = 1;
  }
  for (int64_t k = 0; k < n; ++k) {
    if (!floor[k]) continue;
    locate(pts + 3 * k, ix, iy, iz);
    const int64_t c = column(ix, iy);
    floor[k] = !rises[c] || std::abs(pts[3 * k + 2] - ground[c]) < min_height / 3;
    if (!floor[k] || ground_measured[c]) continue;
    sum[c] += pts[3 * k + 2];
    ++count[c];
  }
  for (size_t c = 0; c < ground.size(); ++c) {
    if (!count[c]) continue;
    ground[c] = float(sum[c] / count[c]);
    ground_measured[c] = 1;
  }
  return floor;
}

// The surface goes on past the outermost points by up to one beam spacing.
void Volume::fitBoxes(const double* o, double angle) {
  const double low[3] = {g.x0, g.y0, g.z0};
  for (const Voxel& v : voxels) {
    const int at[3] = {v.index / g.nz / g.ny, (v.index / g.nz) % g.ny, v.index % g.nz};
    const double range = std::hypot(v.lo[0] - o[0], v.lo[1] - o[1], v.lo[2] - o[2]);
    const double pad = std::max(0.02, range * angle / 2);
    for (int a = 0; a < 3; ++a) {
      const double c = low[a] + at[a] * g.res;
      auto part = [&](double x) { return std::clamp((x - c) / g.res * 255, 0.0, 255.0); };
      box[6 * int64_t(v.index) + a] = uint8_t(std::floor(part(v.lo[a] - pad)));
      box[6 * int64_t(v.index) + a + 3] = uint8_t(std::ceil(part(v.hi[a] + pad)));
    }
  }
}

// Far from the car neighbouring beams hit voxels that don't touch, and camera rays would slip
// between them. Joins two hits if they're no further apart than the beams are at that range and
// nothing shows the space between them is empty. Only for ray tracing: the thinned cloud, the grid
// and the memory use measured voxels only.
void Volume::fillGaps(const double* o, double angle, int max_gap) {
  std::vector<int64_t> add;
  for (const Voxel& v : voxels) {
    const int iz = v.index % g.nz, iy = (v.index / g.nz) % g.ny, ix = v.index / g.nz / g.ny;
    const double range = std::hypot(g.x0 + (ix + 0.5) * g.res - o[0],
                                    g.y0 + (iy + 0.5) * g.res - o[1],
                                    g.z0 + (iz + 0.5) * g.res - o[2]);
    const int gap = std::min(max_gap, int(range * angle / g.res));
    if (gap < 1) continue;
    for (int d = 14; d < 27; ++d) {  // half of the 26 directions: the other hit covers the rest
      const int dx = d / 9 - 1, dy = d / 3 % 3 - 1, dz = d % 3 - 1;
      const double len = std::sqrt(double(dx * dx + dy * dy + dz * dz));
      const int reach = int(gap / len + 1e-9) + 1;
      for (int k = 1; k <= reach; ++k) {
        const int x = ix + k * dx, y = iy + k * dy, z = iz + k * dz;
        if (x < 0 || x >= g.nx || y < 0 || y >= g.ny || z < 0 || z >= g.nz) break;
        const uint8_t s = state[index(x, y, z)];
        if (s == UNKNOWN) continue;
        if (s == OCCUPIED)
          for (int j = 1; j < k; ++j) add.push_back(index(ix + j * dx, iy + j * dy, iz + j * dz));
        break;
      }
    }
  }
  for (const int64_t i : add) state[i] = INFERRED;
}

// LiDAR rings leave gaps of several metres. Interpolating between the measured cells on either
// side (exact on a constant slope) avoids the steps that copying the nearest height would make.
// Past the last ring the road is assumed to keep its overall slope: a plane is fitted, taken out
// before filling and put back after.
void Volume::fillGround(double default_ground) {
  double n = 0, mx = 0, my = 0, mz = 0, xx = 0, yy = 0, xy = 0, xz = 0, yz = 0;
  for (int pass = 0; pass < 2; ++pass)
    for (int ix = 0; ix < g.nx; ++ix)
      for (int iy = 0; iy < g.ny; ++iy) {
        const int64_t c = column(ix, iy);
        if (!ground_measured[c]) continue;
        if (pass == 0) { ++n; mx += ix; my += iy; mz += ground[c]; continue; }
        const double x = ix - mx / n, y = iy - my / n, z = ground[c] - mz / n;
        xx += x * x; yy += y * y; xy += x * y; xz += x * z; yz += y * z;
      }
  double ax = 0, ay = 0;
  const double det = xx * yy - xy * xy;
  if (n >= 100 && det > 1e-3 * xx * yy) {
    const double limit = 0.2 * g.res;  // no road is steeper than 20%
    ax = std::clamp((xz * yy - yz * xy) / det, -limit, limit);
    ay = std::clamp((yz * xx - xz * xy) / det, -limit, limit);
  }
  auto tilt = [&](double sign) {
    for (int ix = 0; ix < g.nx; ++ix)
      for (int iy = 0; iy < g.ny; ++iy) ground[column(ix, iy)] += float(sign * (ax * ix + ay * iy));
  };
  tilt(-1);
  std::vector<uint8_t> known(ground_measured);
  for (int pass = 0; pass < 3; ++pass) {
    std::vector<float> val(ground.size(), 0.f), wgt(ground.size(), 0.f);
    auto line = [&](int64_t start, int64_t stride, int n) {
      int prev = -1;
      for (int i = 0; i < n; ++i) {
        const int64_t c = start + i * stride;
        if (!known[c]) continue;
        if (prev >= 0 && i - prev > 1) {
          const float a = ground[start + prev * stride], b = ground[c];
          const float w = 1.f / float(i - prev);
          for (int j = prev + 1; j < i; ++j) {
            val[start + j * stride] += w * (a + (b - a) * float(j - prev) * w);
            wgt[start + j * stride] += w;
          }
        }
        prev = i;
      }
    };
    for (int ix = 0; ix < g.nx; ++ix) line(column(ix, 0), 1, g.ny);
    for (int iy = 0; iy < g.ny; ++iy) line(iy, g.ny, g.nx);
    bool changed = false;
    for (size_t c = 0; c < ground.size(); ++c) {
      if (known[c] || wgt[c] == 0.f) continue;
      ground[c] = val[c] / wgt[c];
      known[c] = 1;
      changed = true;
    }
    if (!changed) break;
  }
  // Outside the measured area: spread the nearest known height outwards.
  std::vector<int32_t> queue;
  queue.reserve(ground.size());
  for (size_t c = 0; c < ground.size(); ++c) if (known[c]) queue.push_back(int32_t(c));
  if (queue.empty()) {
    std::fill(ground.begin(), ground.end(), float(default_ground));
    return;
  }
  for (size_t q = 0; q < queue.size(); ++q) {
    const int ix = queue[q] / g.ny, iy = queue[q] % g.ny;
    const int nb[4][2] = {{ix - 1, iy}, {ix + 1, iy}, {ix, iy - 1}, {ix, iy + 1}};
    for (const auto& m : nb) {
      if (m[0] < 0 || m[0] >= g.nx || m[1] < 0 || m[1] >= g.ny) continue;
      const int64_t c = column(m[0], m[1]);
      if (known[c]) continue;
      known[c] = 1;
      ground[c] = ground[queue[q]];
      queue.push_back(int32_t(c));
    }
  }
  tilt(1);
}

double Volume::groundAt(double x, double y) const {
  const double fx = std::clamp((x - g.x0) / g.res - 0.5, 0.0, double(g.nx - 1));
  const double fy = std::clamp((y - g.y0) / g.res - 0.5, 0.0, double(g.ny - 1));
  const int ix = std::min(int(fx), g.nx - 2), iy = std::min(int(fy), g.ny - 2);
  const double a = fx - ix, b = fy - iy;
  return (1 - a) * ((1 - b) * ground[column(ix, iy)] + b * ground[column(ix, iy + 1)]) +
         a * ((1 - b) * ground[column(ix + 1, iy)] + b * ground[column(ix + 1, iy + 1)]);
}

// Marks what each LiDAR ray passed through as free. One ray per end voxel keeps this cheap.
void Volume::carve(const float* pts, int64_t n, const double* o) {
  const float of[3] = {float(o[0]), float(o[1]), float(o[2])};
  int s[3];
  const bool inside = locate(of, s[0], s[1], s[2]);
  const double lo0[3] = {g.x0, g.y0, g.z0};
  const int64_t stride[3] = {int64_t(g.ny) * g.nz, g.nz, 1};
  for (int64_t k = 0; k < n; ++k) {
    const float* p = pts + 3 * k;
    double d[3] = {p[0] - o[0], p[1] - o[1], p[2] - o[2]};
    const double len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (!(len > 1e-6) || !std::isfinite(len)) continue;
    for (double& v : d) v /= len;
    int ix, iy, iz;
    if (!locate(p, ix, iy, iz)) {  // ends outside: use the voxel where it leaves
      double t_exit = len;
      const double lo[3] = {g.x0, g.y0, g.z0};
      const int m[3] = {g.nx, g.ny, g.nz};
      for (int a = 0; a < 3; ++a) {
        if (std::abs(d[a]) < 1e-12) continue;
        t_exit = std::min(t_exit, ((d[a] > 0 ? lo[a] + m[a] * g.res : lo[a]) - o[a]) / d[a]);
      }
      const double t = t_exit - 1e-4;
      const float e[3] = {float(o[0] + t * d[0]), float(o[1] + t * d[1]), float(o[2] + t * d[2])};
      if (t <= 0 || !locate(e, ix, iy, iz)) continue;
    }
    uint8_t& done = ray_done_[index(ix, iy, iz)];
    if (done) continue;
    done = 1;
    if (!inside) {
      traverse(o, d, len, [&](int x, int y, int z, double, double) {
        uint8_t& v = state[index(x, y, z)];
        if (v == UNKNOWN) v = FREE;
        return false;
      });
      continue;
    }
    // Both ends are known, so count the steps on each axis instead of checking bounds.
    const int e[3] = {ix, iy, iz};
    int left[3];
    int64_t jump[3], at = index(s[0], s[1], s[2]);
    double next[3], delta[3];
    for (int a = 0; a < 3; ++a) {
      const int diff = e[a] - s[a];
      left[a] = std::abs(diff);
      jump[a] = diff > 0 ? stride[a] : -stride[a];
      next[a] = left[a] ? (lo0[a] + (s[a] + (diff > 0)) * g.res - o[a]) / d[a] : kInf;
      delta[a] = left[a] ? g.res / std::abs(d[a]) : 0;
    }
    // Separate variables, not arrays, so the loop runs in registers.
    double nx = next[0], ny = next[1], nz = next[2];
    int lx = left[0], ly = left[1], lz = left[2];
    uint8_t* const cells = state.data();
    for (int steps = lx + ly + lz; steps >= 0; --steps) {
      cells[at] |= FREE & uint8_t(cells[at] == UNKNOWN);
      if (steps == 0) break;
      const bool ax = nx < ny && nx < nz, ay = !ax && ny < nz, az = !ax && !ay;
      at += ax ? jump[0] : (ay ? jump[1] : jump[2]);
      lx -= ax; ly -= ay; lz -= az;
      nx = ax ? (lx ? nx + delta[0] : kInf) : nx;
      ny = ay ? (ly ? ny + delta[1] : kInf) : ny;
      nz = az ? (lz ? nz + delta[2] : kInf) : nz;
    }
  }
}

int32_t Volume::raytrace(const double* o, const double* dir, double max_dist, double* point,
                         double* dist, int32_t* voxel) const {
  const double len = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
  int32_t kind = NO_HIT_MAX_DIST;
  double t_hit = max_dist;
  voxel[0] = voxel[1] = voxel[2] = -1;
  if (!(len > 1e-9) || !std::isfinite(len)) {
    for (int k = 0; k < 3; ++k) point[k] = std::nan("");
    *dist = std::nan("");
    return NO_HIT_LEFT_VOLUME;
  }
  const double d[3] = {dir[0] / len, dir[1] / len, dir[2] / len};
  auto above = [&](double t) {
    return o[2] + t * d[2] - groundAt(o[0] + t * d[0], o[1] + t * d[1]);
  };
  const bool inside = traverse(o, d, max_dist, [&](int x, int y, int z, double t0, double t1) {
    const int64_t at = index(x, y, z);
    double t_obs = kInf;
    if (state[at] == INFERRED) {
      t_obs = t0;
    } else if (state[at] == OCCUPIED) {
      const uint8_t* b = &box[6 * at];
      const double c[3] = {g.x0 + x * g.res, g.y0 + y * g.res, g.z0 + z * g.res};
      double a0 = t0, a1 = t1;
      for (int k = 0; k < 3; ++k) {
        const double lo = c[k] + b[k] * g.res / 255 - o[k];
        const double hi = c[k] + b[k + 3] * g.res / 255 - o[k];
        if (std::abs(d[k]) < 1e-12) {
          if (lo > 1e-9 || hi < -1e-9) a1 = -kInf;
          continue;
        }
        a0 = std::max(a0, std::min(lo / d[k], hi / d[k]));
        a1 = std::min(a1, std::max(lo / d[k], hi / d[k]));
      }
      if (a0 <= a1 + 1e-9) t_obs = a0;
    }
    // Exact ground crossing: a 0.2 m thick ground layer would put hits metres too close.
    // Interpolating is slow, so skip it while the ray is above all the ground around it.
    double t_gnd = kInf;
    if (o[2] + (d[2] < 0 ? t1 : t0) * d[2] <= ground_max_[column(x, y)]) {
      const double h_out = above(t1);
      if (h_out <= 0) {
        const double h_in = above(t0);
        t_gnd = h_in <= 0 ? t0 : t0 + (t1 - t0) * h_in / (h_in - h_out);
      }
    }
    if (t_obs == kInf && t_gnd == kInf) return false;
    kind = t_obs <= t_gnd ? HIT_OBSTACLE : HIT_GROUND;
    t_hit = std::min(t_obs, t_gnd);
    voxel[0] = x; voxel[1] = y; voxel[2] = z;
    return true;
  });
  if (!inside) { kind = NO_HIT_LEFT_VOLUME; t_hit = std::nan(""); }
  for (int k = 0; k < 3; ++k) point[k] = o[k] + t_hit * d[k];
  *dist = t_hit;
  return kind;
}

void Volume::flatten(double low, double high, double free_below, const float* mem, int64_t n_mem,
                     int8_t* grid, float* bottom, float* top, float* overhead,
                     uint8_t* source) const {
  const float nan = std::nanf("");
  const int64_t nc = int64_t(g.nx) * g.ny;
  std::fill(bottom, bottom + nc, nan);
  std::fill(top, top + nc, nan);
  std::fill(overhead, overhead + nc, nan);
  std::fill(source, source + nc, uint8_t(0));
  for (int64_t c = 0; c < nc; ++c) {
    bool free = ground_measured[c];
    // Only a ray near the ground shows a cell is free; one passing overhead says nothing.
    const int z1 = std::min(g.nz - 1, int(std::floor((ground[c] + free_below - g.z0) / g.res)));
    for (int z = std::max(0, int(std::floor((ground[c] - g.z0) / g.res))); z <= z1 && !free; ++z)
      free = state[c * g.nz + z] == FREE;
    grid[c] = free ? 0 : -1;
  }
  auto add = [&](int64_t c, float zmin, float zmax, uint8_t src) {
    const float a = zmin - ground[c], b = zmax - ground[c];  // height above the local ground
    if (b >= low && a <= high) {
      if (src == 2 && source[c] == 1) return;  // seen now beats remembered
      grid[c] = 100;
      source[c] = src;
      bottom[c] = std::isnan(bottom[c]) ? a : std::min(bottom[c], a);
      top[c] = std::isnan(top[c]) ? b : std::max(top[c], b);
    } else if (a > high) {
      overhead[c] = std::isnan(overhead[c]) ? a : std::min(overhead[c], a);
    }
  };
  for (const Voxel& v : voxels) add(v.index / g.nz, v.lo[2], v.hi[2], 1);
  int ix, iy, iz;
  for (int64_t k = 0; k < n_mem; ++k)
    if (locate(mem + 3 * k, ix, iy, iz)) add(column(ix, iy), mem[3 * k + 2], mem[3 * k + 2], 2);
}

}  // namespace voxel_3d

// C interface, loaded from Python with ctypes (no extra dependency).
using voxel_3d::Volume;
extern "C" {
Volume* vx_create(int nx, int ny, int nz, double res, double x0, double y0, double z0) {
  return new Volume({nx, ny, nz, res, x0, y0, z0});
}
void vx_destroy(Volume* v) { delete v; }
void vx_build(Volume* v, const float* gp, int64_t ng, const float* op, int64_t no,
              const double* origin, double default_ground, double min_height,
              double gap_angle, int max_gap) {
  v->build(gp, ng, op, no, origin, default_ground, min_height, gap_angle, max_gap);
}
void vx_load(Volume* v, const uint8_t* state, const float* ground, const uint8_t* measured,
             const uint8_t* boxes, int64_t n_boxes) {
  v->load(state, ground, measured, boxes, n_boxes);
}
uint8_t* vx_boxes(Volume* v) { return v->box.data(); }
uint8_t* vx_state(Volume* v) { return v->state.data(); }
float* vx_ground(Volume* v) { return v->ground.data(); }
uint8_t* vx_ground_measured(Volume* v) { return v->ground_measured.data(); }
int64_t vx_count(Volume* v) { return int64_t(v->voxels.size()); }
void vx_cloud(Volume* v, float* out) {
  for (const auto& p : v->voxels) {
    *out++ = float(p.sx / p.count); *out++ = float(p.sy / p.count); *out++ = float(p.sz / p.count);
  }
}
void vx_raytrace(Volume* v, const double* o, const double* d, const double* max_dist, int64_t n,
                 double* point, double* dist, int32_t* voxel, int32_t* kind) {
  for (int64_t k = 0; k < n; ++k)
    kind[k] = v->raytrace(o + 3 * k, d + 3 * k, max_dist[k], point + 3 * k, dist + k, voxel + 3 * k);
}
void vx_flatten(Volume* v, double low, double high, double free_below, const float* mem,
                int64_t n_mem, int8_t* grid, float* bottom, float* top, float* overhead,
                uint8_t* source) {
  v->flatten(low, high, free_below, mem, n_mem, grid, bottom, top, overhead, source);
}
}
