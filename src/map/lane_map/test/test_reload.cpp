#include <gtest/gtest.h>

#include "lane_map/core/reload.hpp"

using lane_map::core::ReloadTracker;

TEST(Reload, LoadsANewMapOnce)
{
  ReloadTracker t(5.0);
  EXPECT_TRUE(t.should_load("Town02", "aaaa", 0));
  t.loaded("Town02", "aaaa", 0, true);
  EXPECT_FALSE(t.should_load("Town02", "aaaa", 1000));
}

TEST(Reload, SameNameAndLengthButDifferentContent)
{
  ReloadTracker t(5.0);
  t.loaded("Town02", "aaaa", 0, true);
  EXPECT_TRUE(t.should_load("Town02", "aaab", 0.1));
  EXPECT_TRUE(t.should_load("Town03", "aaaa", 0.1));
}

TEST(Reload, FailedLoadIsRetriedUntilItWorks)
{
  ReloadTracker t(5.0);
  t.loaded("Town02", "aaaa", 10, false);
  EXPECT_FALSE(t.should_load("Town02", "aaaa", 14.9));  // not every tick
  EXPECT_TRUE(t.should_load("Town02", "aaaa", 15));
  t.loaded("Town02", "aaaa", 15, false);
  EXPECT_FALSE(t.should_load("Town02", "aaaa", 19.9));
  EXPECT_TRUE(t.should_load("Town02", "aaaa", 20));
  t.loaded("Town02", "aaaa", 20, true);
  EXPECT_FALSE(t.should_load("Town02", "aaaa", 1000));
}

TEST(Reload, ACorrectedMapDoesNotWaitForTheRetry)
{
  ReloadTracker t(5.0);
  t.loaded("Town02", "bad", 10, false);
  EXPECT_TRUE(t.should_load("Town02", "good", 10.1));
}
