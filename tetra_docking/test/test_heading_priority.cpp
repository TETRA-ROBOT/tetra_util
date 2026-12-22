#include <gtest/gtest.h>

#include <cmath>

#include "tetra_docking/heading_priority.hpp"

using tetra_docking::shiftTowardRobotLateral;

// 도크 자세 (1, 0), +x 를 봄. 로봇은 도크 앞(-x 쪽)에 있다
TEST(HeadingPriority, FarAwayKeepsTheDockPose)
{
  double x = 1.0, y = 0.0;
  const auto s = shiftTowardRobotLateral(x, y, 0.0, 0.0, 0.02, 0.15, 0.40);
  EXPECT_NEAR(s.remaining, 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(s.weight, 0.0);
  EXPECT_DOUBLE_EQ(y, 0.0);
}

TEST(HeadingPriority, NearTheDockFollowsTheRobotLateral)
{
  double x = 1.0, y = 0.0;
  const auto s = shiftTowardRobotLateral(x, y, 0.0, 0.9, -0.005, 0.15, 0.40);
  EXPECT_NEAR(s.lateral, -0.005, 1e-9);
  EXPECT_DOUBLE_EQ(s.weight, 1.0);
  EXPECT_NEAR(y, -0.005, 1e-9);
  EXPECT_DOUBLE_EQ(x, 1.0);  // 깊이는 그대로
}

TEST(HeadingPriority, BlendsInBetweenAndOnARotatedAxis)
{
  // 도크가 +y 를 봄: 로봇 왼쪽 + = -x
  double x = 0.0, y = 1.0;
  const auto s = shiftTowardRobotLateral(x, y, M_PI / 2, -0.02, 1.0 - 0.275, 0.15, 0.40);
  EXPECT_NEAR(s.remaining, 0.275, 1e-9);
  EXPECT_NEAR(s.lateral, 0.02, 1e-9);
  EXPECT_NEAR(s.weight, 0.5, 1e-9);
  EXPECT_NEAR(x, -0.01, 1e-9);
  EXPECT_NEAR(y, 1.0, 1e-9);
}

TEST(HeadingPriority, OffWhenFarIsNotBeyondNear)
{
  double x = 1.0, y = 0.0;
  EXPECT_DOUBLE_EQ(shiftTowardRobotLateral(x, y, 0.0, 0.9, 0.05, 0.0, 0.0).weight, 0.0);
  EXPECT_DOUBLE_EQ(y, 0.0);
}
