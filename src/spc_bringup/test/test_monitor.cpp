#include <chrono>
#include <gtest/gtest.h>
#include "spc_bringup/monitor.hpp"

using spc_bringup::Reception;
using spc_bringup::TfOwners;
using namespace std::chrono_literals;

TEST(TfOwners, TracksPerChildAndDetectsPublisherChange)
{
  TfOwners owners;
  owners.observe("base_link", "tof2", true, {1});
  owners.observe("base_link", "tof2", true, {1});
  owners.observe("base_link", "tof3", true, {2});
  EXPECT_EQ(owners.missing().find("tof2"), std::string::npos);
  EXPECT_NE(owners.missing().find("tof4"), std::string::npos);
  EXPECT_THROW(owners.observe("base_link", "tof2", true, {2}), std::runtime_error);
}

TEST(TfOwners, RejectsInvalidTreeAndUnknownIdentity)
{
  TfOwners owners;
  EXPECT_THROW(owners.observe("map", "panel_map", false, {1}), std::runtime_error);
  EXPECT_THROW(owners.observe("odom", "base_link", false, {1}), std::runtime_error);
  EXPECT_THROW(owners.observe("panel_map", "panel_odom", true, {1}), std::runtime_error);
  EXPECT_THROW(owners.observe("base_link", "tof4", false, {1}), std::runtime_error);
  EXPECT_THROW(owners.observe("base_link", "tof4", true, {0, 0}), std::runtime_error);
}

TEST(TfOwners, OnlyCompleteAfterAllExpectedEdges)
{
  TfOwners owners;
  owners.observe("other", "unrelated", true, {3});
  owners.observe("panel_map", "panel_odom", false, {1});
  owners.observe("panel_odom", "base_link", false, {1});
  for (const auto child : {"front_cam", "rear_cam", "imu760", "tof1", "tof2", "tof3", "tof4"}) {
    owners.observe("base_link", child, true, {2});
  }
  EXPECT_EQ(owners.missing(), "roller_brush");
  owners.observe("base_link", "roller_brush", true, {2});
  EXPECT_TRUE(owners.missing().empty());
}

TEST(Reception, IncludesOngoingSilenceInGapAndAverage)
{
  const Reception::Time start{};
  Reception rx(start);
  EXPECT_DOUBLE_EQ(rx.hz(start), 0);
  EXPECT_DOUBLE_EQ(rx.max_gap_s(start + 1s), 1);
  rx.record(start + 1s);
  rx.record(start + 1250ms);
  EXPECT_DOUBLE_EQ(rx.hz(start + 2s), 1);
  EXPECT_DOUBLE_EQ(rx.max_gap_s(start + 2s), 1);
  EXPECT_DOUBLE_EQ(rx.max_gap_s(start + 2750ms), 1.5);
  rx.record(start + 3s);
  EXPECT_DOUBLE_EQ(rx.max_gap_s(start + 3100ms), 1.75);
}
