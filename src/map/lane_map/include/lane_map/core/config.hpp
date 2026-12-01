// Every number lane_map uses. Filled from config/params.yaml by the node; the
// defaults here match that file so tests can use Config{} directly.
#pragma once

namespace lane_map::core
{

struct Config
{
  double sample_spacing_m = 0.5;       // m between centre-line points
  double default_speed_limit_mps = 13.4;  // m/s (30 mph), for roads the map gives no limit
  double min_lane_width_m = 0.05;      // m; lanes never wider than this are dropped
  // Links the map declares are kept only if they can be driven:
  double connect_tolerance_m = 0.5;         // m; largest gap between the two lanes' ends
  double connect_height_tolerance_m = 1.0;  // m; largest height difference
  // Links the map doesn't declare are inferred only if they line up this well:
  double infer_tolerance_m = 0.1;               // m; gap between the lanes' centre lines
  double infer_heading_tolerance_rad = 0.2;     // rad (11 deg)
};

}  // namespace lane_map::core
