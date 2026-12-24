#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "tetra_docking/undock_extension.hpp"

using tetra_docking::extendUndockStaging;
using tetra_docking::validUndockStagingDistance;

// H 충전기: YAML 0.4 m 대신 준비 지점까지 1.0 m
TEST(UndockExtension, ReachesTheRequestedDistance)
{
  double x = -0.4, y = 0.0;
  EXPECT_TRUE(extendUndockStaging(x, y, 0.0, 0.0, 0.0, 0.0, 1.0));
  EXPECT_NEAR(x, -1.0, 1e-9);
  EXPECT_NEAR(y, 0.0, 1e-9);
}

// M 충전기는 0.7 m 를 나와야 다리를 벗어난다. 준비 지점이 0.5 m 여도 줄이지 않는다
TEST(UndockExtension, NeverShorterThanYaml)
{
  double x = 0.7, y = 0.0;
  EXPECT_FALSE(extendUndockStaging(x, y, 0.0, 0.0, 0.0, 0.0, 0.5));
  EXPECT_NEAR(x, 0.7, 1e-9);
}

TEST(UndockExtension, ZeroAndInvalidKeepYaml)
{
  for (const double requested : {0.0, -1.0, 2.5, std::numeric_limits<double>::quiet_NaN()}) {
    double x = -0.4, y = 0.0;
    EXPECT_FALSE(extendUndockStaging(x, y, 0.0, 0.0, 0.0, 0.0, requested));
    EXPECT_NEAR(x, -0.4, 1e-9);
  }
  double x = 1.0, y = 1.0;
  EXPECT_FALSE(extendUndockStaging(x, y, 1.0, 1.0, 1.0, 1.0, 1.0));
}

// 후진 도킹(M)은 staging 이 로봇 앞쪽이다. 비스듬한 축에서도 그 방향으로만 늘린다
TEST(UndockExtension, FollowsTheStagingDirection)
{
  const double yaw = 0.6;
  double x = 1.0 + 0.7 * std::cos(yaw), y = 2.0 + 0.7 * std::sin(yaw);
  EXPECT_TRUE(extendUndockStaging(x, y, 1.0, 2.0, 1.0, 2.0, 1.3));
  EXPECT_NEAR(x, 1.0 + 1.3 * std::cos(yaw), 1e-9);
  EXPECT_NEAR(y, 2.0 + 1.3 * std::sin(yaw), 1e-9);
}

// 작업대 축으로 나올 때: 로봇이 도크 자세보다 5 cm 덜 들어가 있고 옆으로 3 cm 여도 로봇에서 1.5 m, 축 위에 선다
TEST(UndockExtension, MeasuresFromTheRobotAlongTheLockedAxis)
{
  double x = -1.4, y = 0.0;
  EXPECT_TRUE(extendUndockStaging(x, y, 0.0, 0.0, -0.05, 0.03, 1.5));
  EXPECT_NEAR(x, -1.55, 1e-9);
  EXPECT_NEAR(y, 0.0, 1e-9);
}

TEST(UndockExtension, ParameterRange)
{
  EXPECT_TRUE(validUndockStagingDistance(0.0));
  EXPECT_TRUE(validUndockStagingDistance(2.0));
  EXPECT_FALSE(validUndockStagingDistance(2.01));
  EXPECT_FALSE(validUndockStagingDistance(-0.1));
  EXPECT_FALSE(validUndockStagingDistance(std::numeric_limits<double>::infinity()));
}
