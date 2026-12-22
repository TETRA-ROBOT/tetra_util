#include <gtest/gtest.h>

#include <cmath>

#include "tetra_docking/axis_follow.hpp"

using tetra_docking::AxisFollowParams;
using tetra_docking::PocketCenter;
using tetra_docking::PocketPose;
using tetra_docking::WallHeading;

namespace
{
WallHeading wallAt(double depth, double offset)
{
  WallHeading w;
  w.found = true;
  w.offset = offset;
  // 벽 가운데는 돌린 축 위 depth 앞
  w.middle = {depth * std::cos(offset), depth * std::sin(offset)};
  return w;
}
}  // namespace

TEST(AxisFollow, NoWallNoCorrection)
{
  EXPECT_FALSE(tetra_docking::axisCorrection(WallHeading{}, PocketCenter{}, 0.6, AxisFollowParams{}).accepted);
}

TEST(AxisFollow, SameWallKeepsTheDockPose)
{
  const auto c = tetra_docking::axisCorrection(wallAt(0.6, 0.0), PocketCenter{}, 0.6, AxisFollowParams{});
  ASSERT_TRUE(c.accepted);
  EXPECT_NEAR(c.yaw, 0.0, 1e-9);
  EXPECT_NEAR(c.depth, 0.0, 1e-9);
  EXPECT_NEAR(c.lateral, 0.0, 1e-9);
}

// odom 방향이 실제보다 틀어지면 벽이 odom 에서 돌아 보인다. 그만큼 축을 돌려 따라간다 (평활 gain)
TEST(AxisFollow, FollowsATurnedWallWithGain)
{
  PocketCenter center;
  center.found = true;
  center.lateral = -0.02;
  AxisFollowParams params;
  params.gain = 0.5;
  const auto c = tetra_docking::axisCorrection(wallAt(0.64, 0.04), center, 0.6, params);
  ASSERT_TRUE(c.accepted);
  EXPECT_NEAR(c.yaw, 0.02, 1e-9);
  EXPECT_NEAR(c.lateral, -0.01, 1e-9);
  EXPECT_NEAR(c.depth, 0.02, 1e-9);
}

TEST(AxisFollow, RejectsAJump)
{
  EXPECT_FALSE(tetra_docking::axisCorrection(wallAt(0.6, 0.2), PocketCenter{}, 0.6, AxisFollowParams{}).accepted);
  EXPECT_FALSE(tetra_docking::axisCorrection(wallAt(0.75, 0.0), PocketCenter{}, 0.6, AxisFollowParams{}).accepted);
  PocketCenter far;
  far.found = true;
  far.lateral = 0.1;
  EXPECT_FALSE(tetra_docking::axisCorrection(wallAt(0.6, 0.0), far, 0.6, AxisFollowParams{}).accepted);
}

// 반복해서 따라가면 실제 벽에 수렴한다
TEST(AxisFollow, ConvergesOnTheWall)
{
  // 실제 도크 자세 (odom): (1, 0.03) 방향 0.08 rad, 벽은 그 앞 0.6 m. 지금 믿는 도크 자세는 (1, 0) 방향 0
  const PocketPose truth{1.0, 0.03, 0.08};
  const PocketPose wall = tetra_docking::composePose(truth, PocketPose{0.6, 0.0, 0.0});
  PocketPose dock{1.0, 0.0, 0.0};
  for (int i = 0; i < 40; ++i) {
    // 지금 도크 자세 기준에서 본 벽과 다리 가운데
    const PocketPose wall_in_dock = tetra_docking::composePose(tetra_docking::invertPose(dock), wall);
    WallHeading w;
    w.found = true;
    w.offset = wall_in_dock.yaw;
    w.middle = {wall_in_dock.x, wall_in_dock.y};
    const PocketPose turned = tetra_docking::composePose(dock, PocketPose{0.0, 0.0, w.offset});
    PocketCenter center;
    center.found = true;
    center.lateral = tetra_docking::composePose(tetra_docking::invertPose(turned), truth).y;
    const auto c = tetra_docking::axisCorrection(w, center, 0.6, AxisFollowParams{});
    ASSERT_TRUE(c.accepted);
    dock = tetra_docking::applyAxisCorrection(dock, c);
  }
  EXPECT_NEAR(dock.x, truth.x, 1e-3);
  EXPECT_NEAR(dock.y, truth.y, 1e-3);
  EXPECT_NEAR(dock.yaw, truth.yaw, 1e-3);
}
