// Which lanes lead into which, on small maps written for each case. All roads
// run east along y = 0 unless stated, so every expected link is obvious.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "OpenDriveMap.h"
#include "lane_map/core/build.hpp"

using namespace lane_map::core;
using Ids = std::vector<std::string>;

namespace
{
std::string lane(int id, double width, const std::string& link = "", double slope = 0)
{
  return "<lane id=\"" + std::to_string(id) + "\" type=\"driving\" level=\"false\"><link>" + link +
         "</link><width sOffset=\"0\" a=\"" + std::to_string(width) + "\" b=\"" + std::to_string(slope) +
         "\" c=\"0\" d=\"0\"/></lane>";
}

std::string section(double s, const std::string& right, const std::string& left = "")
{
  return "<laneSection s=\"" + std::to_string(s) + "\">" + (left.empty() ? "" : "<left>" + left + "</left>") +
         "<center><lane id=\"0\" type=\"none\" level=\"false\"/></center>" +
         (right.empty() ? "" : "<right>" + right + "</right>") + "</laneSection>";
}

std::string road(int id, double x, double length, const std::string& link, const std::string& sections,
                 const std::string& rule = "RHT", double y = 0, double z = 0, double offset_at = -1, double offset = 0)
{
  const std::string lane_offset =
      offset_at < 0 ? "" : "<laneOffset s=\"0\" a=\"0\" b=\"0\" c=\"0\" d=\"0\"/><laneOffset s=\"" +
                               std::to_string(offset_at) + "\" a=\"" + std::to_string(offset) + "\" b=\"0\" c=\"0\" d=\"0\"/>";
  return "<road id=\"" + std::to_string(id) + "\" name=\"\" length=\"" + std::to_string(length) +
         "\" junction=\"-1\" rule=\"" + rule + "\"><link>" + link + "</link><planView><geometry s=\"0\" x=\"" +
         std::to_string(x) + "\" y=\"" + std::to_string(y) + "\" hdg=\"0\" length=\"" + std::to_string(length) +
         "\"><line/></geometry></planView><elevationProfile><elevation s=\"0\" a=\"" + std::to_string(z) +
         "\" b=\"0\" c=\"0\" d=\"0\"/></elevationProfile><lanes>" + lane_offset + sections + "</lanes></road>";
}

std::string next(int id) { return "<successor elementType=\"road\" elementId=\"" + std::to_string(id) + "\" contactPoint=\"start\"/>"; }
std::string prev(int id) { return "<predecessor elementType=\"road\" elementId=\"" + std::to_string(id) + "\" contactPoint=\"end\"/>"; }
std::string to(int id) { return "<successor id=\"" + std::to_string(id) + "\"/>"; }
std::string from(int id) { return "<predecessor id=\"" + std::to_string(id) + "\"/>"; }

LaneNetwork build(const std::string& roads)
{
  return build_network(load_map_string("<?xml version=\"1.0\"?><OpenDRIVE><header revMajor=\"1\" revMinor=\"4\"/>" +
                                       roads + "</OpenDRIVE>"), Config{});
}
}  // namespace

// Town03-07 have 1-40 cm roads. Being shorter than the tolerance must not make
// a lane lead into itself, or let the lane before it jump straight over it.
TEST(Connectivity, VeryShortRoadIsNeitherSkippedNorLooped)
{
  for (const std::string rule : {"RHT", "LHT"})
  {
    SCOPED_TRACE(rule);
    const std::string a = section(0, lane(-1, 3.5, to(-1)), lane(1, 3.5, to(1)));
    const std::string b = section(0, lane(-1, 3.5, from(-1) + to(-1)), lane(1, 3.5, from(1) + to(1)));
    const std::string c = section(0, lane(-1, 3.5, from(-1)), lane(1, 3.5, from(1)));
    const LaneNetwork net = build(road(1, 0, 50, next(2), a, rule) + road(2, 50, 0.2, prev(1) + next(3), b, rule) +
                                  road(3, 50.2, 50, prev(2), c, rule));
    const std::string east = rule == "RHT" ? "/0/-1" : "/0/1", west = rule == "RHT" ? "/0/1" : "/0/-1";
    EXPECT_EQ(net.lanes.at("1" + east).successors, Ids{"2" + east});
    EXPECT_EQ(net.lanes.at("2" + east).successors, Ids{"3" + east});
    EXPECT_EQ(net.lanes.at("3" + west).successors, Ids{"2" + west});
    EXPECT_EQ(net.lanes.at("2" + west).successors, Ids{"1" + west});
  }
}

TEST(Connectivity, ShortDeadEndDoesNotLeadIntoItself)
{
  const LaneNetwork net = build(road(1, 0, 0.2, "", section(0, lane(-1, 3.5))));
  EXPECT_TRUE(net.lanes.at("1/0/-1").successors.empty());
}

// Roadworks shift every lane 2.8 m left at s = 50: lane -2 now lands nearer to
// the new lane -3, but the map says it carries on as lane -2.
TEST(Connectivity, DeclaredLinkWinsOverANearerLane)
{
  const LaneNetwork net = build(road(1, 0, 100, "",
      section(0, lane(-1, 3.75, to(-1)) + lane(-2, 3.75, to(-2))) +
      section(50, lane(-1, 3.75, from(-1)) + lane(-2, 3.75, from(-2)) + lane(-3, 3.75)), "RHT", 0, 0, 50, 2.8));
  EXPECT_EQ(net.lanes.at("1/0/-1").successors, Ids{"1/1/-1"});
  EXPECT_EQ(net.lanes.at("1/0/-2").successors, Ids{"1/1/-2"});
}

// A declared link that jumps a whole lane sideways can't be driven (Town03's 1608/0/-2).
TEST(Connectivity, DeclaredLinkThatDoesNotTouchIsRejectedWithAWarning)
{
  const LaneNetwork net = build(road(1, 0, 100, "",
      section(0, lane(-1, 3.5) + lane(-2, 3.5, to(-1))) + section(50, lane(-1, 3.5))));
  EXPECT_TRUE(net.lanes.at("1/0/-2").successors.empty());
  EXPECT_FALSE(net.warnings.empty());
}

TEST(Connectivity, LaneThatNarrowsToNothingMergesIntoTheOneBesideIt)
{
  const LaneNetwork net = build(road(1, 0, 100, "",
      section(0, lane(-1, 3.5, to(-1)) + lane(-2, 3.5, "", -0.07)) + section(50, lane(-1, 3.5, from(-1)))));
  EXPECT_EQ(net.lanes.at("1/0/-2").successors, Ids{"1/1/-1"});
  // The same merge, this time declared by the map.
  const LaneNetwork declared = build(road(1, 0, 100, "",
      section(0, lane(-1, 3.5, to(-1)) + lane(-2, 3.5, to(-1), -0.07)) + section(50, lane(-1, 3.5, from(-1)))));
  EXPECT_EQ(declared.lanes.at("1/0/-2").successors, Ids{"1/1/-1"});
  EXPECT_TRUE(declared.warnings.empty());
}

// The map links road 1 to road 2. Road 3 starts at the same spot, but nothing
// says it joins either of them, so it must not become a second way out.
TEST(Connectivity, NoExtraLinkWhenTheMapDeclaresOne)
{
  const LaneNetwork net = build(road(1, 0, 50, next(2), section(0, lane(-1, 3.5, to(-1)))) +
                                road(2, 50, 50, prev(1), section(0, lane(-1, 3.5, from(-1)))) +
                                road(3, 50, 50, "", section(0, lane(-1, 3.5))));
  EXPECT_EQ(net.lanes.at("1/0/-1").successors, Ids{"2/0/-1"});
}

// Nothing declared: only a lane that lines up exactly is inferred, and it's reported.
TEST(Connectivity, InferredLinksAreStrictAndReported)
{
  const std::string one = section(0, lane(-1, 3.5));
  const LaneNetwork good = build(road(1, 0, 50, "", one) + road(2, 50, 50, "", one));
  EXPECT_EQ(good.lanes.at("1/0/-1").successors, Ids{"2/0/-1"});
  EXPECT_FALSE(good.warnings.empty());
  // 1.5 m to the side: overlaps, but isn't a continuation.
  EXPECT_TRUE(build(road(1, 0, 50, "", one) + road(2, 50, 50, "", one, "RHT", 1.5)).lanes.at("1/0/-1").successors.empty());
  // A bridge 5 m above.
  EXPECT_TRUE(build(road(1, 0, 50, "", one) + road(2, 50, 50, "", one, "RHT", 0, 5)).lanes.at("1/0/-1").successors.empty());
}
