#include <gtest/gtest.h>

#include <cmath>

#include "tetra_docking/marker_dock_average.hpp"

using tetra_docking::MarkerDockAverage;
using tetra_docking::PocketPose;
using tetra_docking::dockFromMarker;

namespace
{
double deg(double degrees)
{
  return degrees * M_PI / 180.0;
}
}  // namespace

TEST(MarkerDockAverage, PutsTheDockInFrontOfTheMarkerAlongTheGivenHeading)
{
  // 마커 면 → 도크: 마커 방향 뒤로 0.62 m (H 작업대 external_detection_translation_x)
  const PocketPose dock = dockFromMarker(1.0, 2.0, 0.0, -0.62, 0.0);
  EXPECT_NEAR(dock.x, 0.38, 1e-9);
  EXPECT_NEAR(dock.y, 2.0, 1e-9);
  const PocketPose turned = dockFromMarker(0.0, 0.0, deg(90.0), -0.62, 0.0);
  EXPECT_NEAR(turned.x, 0.0, 1e-9);
  EXPECT_NEAR(turned.y, -0.62, 1e-9);
}

TEST(MarkerDockAverage, AHeadingErrorMovesTheDockSideways)
{
  // 등록 방향을 쓰면 마커 방향이 9 도 틀려도 도크 자리는 옆으로 움직이지 않는다
  const PocketPose good = dockFromMarker(0.0, 0.0, 0.0, -0.62, 0.0);
  const PocketPose noisy = dockFromMarker(0.0, 0.0, deg(9.0), -0.62, 0.0);
  EXPECT_GT(std::abs(noisy.y - good.y), 0.09);
}

TEST(MarkerDockAverage, AveragesPositionAndHeading)
{
  MarkerDockAverage average;
  EXPECT_EQ(average.count(), 0u);
  average.add({1.0, 0.0, deg(-35.0)});
  average.add({1.2, 0.2, deg(-33.0)});
  average.add({1.1, 0.1, deg(-34.0)});
  ASSERT_EQ(average.count(), 3u);
  const PocketPose mean = average.mean();
  EXPECT_NEAR(mean.x, 1.1, 1e-9);
  EXPECT_NEAR(mean.y, 0.1, 1e-9);
  EXPECT_NEAR(mean.yaw, deg(-34.0), 1e-6);
  EXPECT_NEAR(average.yawSpread(), deg(1.0), 1e-6);
  EXPECT_NEAR(average.positionSpread(), std::hypot(0.1, 0.1), 1e-9);
}

TEST(MarkerDockAverage, AveragesHeadingsAcrossPlusMinusPi)
{
  MarkerDockAverage average;
  average.add({0.0, 0.0, deg(179.0)});
  average.add({0.0, 0.0, deg(-179.0)});
  EXPECT_NEAR(std::abs(average.mean().yaw), M_PI, 1e-6);
  EXPECT_NEAR(average.yawSpread(), deg(1.0), 1e-6);
}

TEST(MarkerDockAverage, KeepsOnlyTheNewestSamples)
{
  MarkerDockAverage average;
  for (std::size_t i = 0; i < MarkerDockAverage::kMaxSamples + 10; ++i) {
    average.add({static_cast<double>(i), 0.0, 0.0});
  }
  EXPECT_EQ(average.count(), MarkerDockAverage::kMaxSamples);
  average.reset();
  EXPECT_EQ(average.count(), 0u);
}
