#include <gtest/gtest.h>

#include <limits>

#include "tetra_docking/marker_guide.hpp"

using tetra_docking::MarkerGuideParams;
using tetra_docking::PocketPose;
using tetra_docking::SideClearance;
using tetra_docking::centeringShift;
using tetra_docking::filterShift;
using tetra_docking::markerTrusted;

namespace
{
MarkerGuideParams onParams()
{
  MarkerGuideParams params;
  params.trust_distance = 0.9;
  params.center = true;
  return params;
}

SideClearance sides(double left, double right)
{
  SideClearance clearance;
  clearance.left = left;
  clearance.right = right;
  return clearance;
}
}  // namespace

TEST(MarkerGuide, IgnoresMarkersTooCloseToTheCamera)
{
  const auto params = onParams();
  EXPECT_TRUE(markerTrusted(1.5, params));
  EXPECT_TRUE(markerTrusted(0.9, params));
  EXPECT_FALSE(markerTrusted(0.7, params));
  EXPECT_TRUE(markerTrusted(std::numeric_limits<double>::quiet_NaN(), params));
  MarkerGuideParams off;
  EXPECT_TRUE(markerTrusted(0.1, off));
}

TEST(MarkerGuide, CentersBetweenTheSideWalls)
{
  const auto params = onParams();
  // 로봇이 마커 자세 축 위(y 0)에 있고 왼쪽 여유 0.30, 오른쪽 0.18 → 가운데는 왼쪽 0.06
  auto shift = centeringShift(sides(0.30, 0.18), PocketPose{-0.4, 0.0, 0.0}, params);
  ASSERT_TRUE(shift.has_value());
  EXPECT_NEAR(*shift, 0.06, 1e-9);
  // 로봇이 축에서 오른쪽 0.05 에 있고 양옆이 같으면 가운데도 그 자리
  shift = centeringShift(sides(0.24, 0.24), PocketPose{-0.4, -0.05, 0.0}, params);
  ASSERT_TRUE(shift.has_value());
  EXPECT_NEAR(*shift, -0.05, 1e-9);
}

TEST(MarkerGuide, NeedsBothSidesInsideTheWorkstationAndClampsTheShift)
{
  const auto params = onParams();
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(centeringShift(sides(0.2, inf), PocketPose{-0.4, 0.0, 0.0}, params).has_value());
  // 작업대 밖(도크 자세에서 1.2 m 넘게 앞)
  EXPECT_FALSE(centeringShift(sides(0.2, 0.2), PocketPose{-1.5, 0.0, 0.0}, params).has_value());
  // 많이 돌아 있으면 여유 차이가 각도 때문일 수 있다
  EXPECT_FALSE(centeringShift(sides(0.3, 0.1), PocketPose{-0.4, 0.0, 0.4}, params).has_value());
  auto shift = centeringShift(sides(0.34, 0.0), PocketPose{-0.4, 0.0, 0.0}, params);
  ASSERT_TRUE(shift.has_value());
  EXPECT_NEAR(*shift, 0.10, 1e-9);
  MarkerGuideParams off;
  EXPECT_FALSE(centeringShift(sides(0.3, 0.1), PocketPose{-0.4, 0.0, 0.0}, off).has_value());
}

TEST(MarkerGuide, SmoothsTheShift)
{
  const auto params = onParams();
  EXPECT_NEAR(filterShift(std::nullopt, 0.05, params), 0.05, 1e-9);
  EXPECT_NEAR(filterShift(0.0, 0.10, params), 0.03, 1e-9);
  EXPECT_NEAR(filterShift(0.09, 0.5, params), 0.10, 1e-9);
}
