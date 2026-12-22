#include <gtest/gtest.h>

#include <cmath>

#include "tetra_docking/backward_projection.hpp"

using tetra_docking::compensateBackwardProjection;
using tetra_docking::serverControlTarget;
using tetra_docking::undockDockYaw;

// 앞으로 도킹은 그대로 두고, 서버가 도크 0.25 m 너머를 목표로 쓴다
TEST(BackwardProjection, ForwardDockUntouched)
{
  double x = 4.0, y = 0.0;
  EXPECT_FALSE(compensateBackwardProjection(x, y, 0.0, false));
  serverControlTarget(x, y, 0.0, false);
  EXPECT_NEAR(x, 4.25, 1e-9);
  EXPECT_NEAR(y, 0.0, 1e-9);
}

// 보정하지 않으면 Jazzy 1.3.10 은 후진 도킹 목표를 로봇 쪽 0.25 m 에 둔다 (Gazebo M 에서 멈춘 자리)
TEST(BackwardProjection, JazzyServerPullsBackwardTargetTowardRobot)
{
  double x = 4.0, y = 0.0;
  serverControlTarget(x, y, 0.0, true);
  EXPECT_NEAR(x, 3.75, 1e-9);
}

// 보정하면 후진 도킹도 도크 0.25 m 너머가 제어 목표다 (도크 yaw 가 비스듬해도 축을 따른다)
TEST(BackwardProjection, CompensatedBackwardTargetLiesPastDock)
{
  const double yaw = 0.3;
  double x = 1.0, y = 2.0;
  EXPECT_TRUE(compensateBackwardProjection(x, y, yaw, true));
  serverControlTarget(x, y, yaw, true);
  EXPECT_NEAR(x, 1.0 + 0.25 * std::cos(yaw), 1e-9);
  EXPECT_NEAR(y, 2.0 + 0.25 * std::sin(yaw), 1e-9);
}

// 후진 도킹 언도킹: 충전기를 등진 로봇(yaw pi)에서 staging_x_offset -0.7 이 충전기 반대쪽으로 가고 방향은 로봇 그대로다
TEST(BackwardProjection, BackwardUndockStagingLeavesTheCharger)
{
  const double robot_x = 4.14, robot_yaw = M_PI, staging_x_offset = -0.7, staging_yaw_offset = M_PI;
  const double dock_yaw = undockDockYaw(robot_yaw, true);
  EXPECT_NEAR(robot_x + std::cos(dock_yaw) * staging_x_offset, 3.44, 1e-9);
  EXPECT_NEAR(std::cos(dock_yaw + staging_yaw_offset), std::cos(robot_yaw), 1e-9);
  EXPECT_DOUBLE_EQ(undockDockYaw(0.4, false), 0.4);
}
