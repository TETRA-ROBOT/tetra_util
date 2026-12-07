#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "tetra_docking/line_dock.hpp"

using tetra_docking::LineDockOffset;
using tetra_docking::LineExtractionParams;
using tetra_docking::PlanarPose;
using tetra_docking::Point2;
using tetra_docking::blendPose;
using tetra_docking::closestLineDock;
using tetra_docking::dockPoseFromLine;
using tetra_docking::extractLineSegments;

namespace
{
// (x0,y0)→(x1,y1) 를 step 간격으로 찍는다 (스캔 순서)
void addLine(std::vector<Point2> & points, double x0, double y0, double x1, double y1, double step)
{
  const double length = std::hypot(x1 - x0, y1 - y0);
  const int count = static_cast<int>(length / step);
  for (int i = 0; i <= count; ++i) {
    const double t = static_cast<double>(i) / count;
    points.push_back({x0 + t * (x1 - x0), y0 + t * (y1 - y0)});
  }
}
}  // namespace

TEST(LineDock, FindsPlateWithinLengthRangeAndSkipsLongWall)
{
  // 로봇 앞 1 m 에 폭 0.6 m 판, 그 뒤 2 m 에 4 m 벽
  std::vector<Point2> points;
  addLine(points, 1.0, -0.3, 1.0, 0.3, 0.01);
  addLine(points, 2.0, 0.5, 2.0, 4.5, 0.02);
  LineExtractionParams params;
  params.min_length = 0.4;
  params.max_length = 1.0;
  const auto segments = extractLineSegments(points, params);
  ASSERT_EQ(segments.size(), 1u);
  EXPECT_NEAR(segments[0].length(), 0.6, 0.02);
  EXPECT_NEAR((segments[0].start.x + segments[0].end.x) / 2.0, 1.0, 1e-6);
}

TEST(LineDock, SplitsCornerIntoTwoSegments)
{
  // ㄱ 자 모서리: 두 변 0.6 m. 한 덩어리지만 꺾인 곳에서 나뉘어야 한다
  std::vector<Point2> points;
  addLine(points, 1.0, 0.6, 1.0, 0.0, 0.01);
  addLine(points, 1.0, 0.0, 1.6, 0.0, 0.01);
  LineExtractionParams params;
  params.min_length = 0.4;
  params.max_length = 1.0;
  EXPECT_EQ(extractLineSegments(points, params).size(), 2u);
}

TEST(LineDock, RejectsCurvedAndShortClusters)
{
  std::vector<Point2> points;
  // 반지름 0.3 m 원호 (기둥)
  for (int i = 0; i <= 60; ++i) {
    const double a = -0.8 + i * (1.6 / 60);
    points.push_back({1.5 - 0.3 * std::cos(a), 0.3 * std::sin(a)});
  }
  LineExtractionParams params;
  params.min_length = 0.3;
  params.max_length = 1.2;
  params.split_distance = 0.05;
  params.max_rms = 0.005;
  for (const auto & segment : extractLineSegments(points, params)) {
    EXPECT_LT(segment.rms, params.max_rms);
  }
  // 점이 너무 적은 짧은 조각은 버린다
  std::vector<Point2> tiny;
  addLine(tiny, 1.0, 0.0, 1.0, 0.5, 0.1);
  EXPECT_TRUE(extractLineSegments(tiny, params).empty());
}

TEST(LineDock, DockPoseFacesLineAtUserOffset)
{
  // 판은 x=1 위에 y -0.3~0.3. 센서는 원점. 판에서 0.5 m 앞, 마주 보면 왼쪽(+y) 0.1 m, 5도 더 돌림
  tetra_docking::LineSegment segment;
  segment.start = {1.0, -0.3};
  segment.end = {1.0, 0.3};
  LineDockOffset offset;
  offset.distance = 0.5;
  offset.lateral = 0.1;
  offset.yaw = 0.0873;
  const PlanarPose dock = dockPoseFromLine(segment, {0.0, 0.0}, offset);
  EXPECT_NEAR(dock.x, 0.5, 1e-9);
  EXPECT_NEAR(dock.y, 0.1, 1e-9);
  EXPECT_NEAR(dock.yaw, 0.0873, 1e-9);
  // 선분 방향을 뒤집어도 (스캔 순서) 같은 자세
  std::swap(segment.start, segment.end);
  const PlanarPose same = dockPoseFromLine(segment, {0.0, 0.0}, offset);
  EXPECT_NEAR(same.x, dock.x, 1e-9);
  EXPECT_NEAR(same.y, dock.y, 1e-9);
  EXPECT_NEAR(same.yaw, dock.yaw, 1e-9);
}

TEST(LineDock, BackwardDockingTurnsAwayFromLine)
{
  // 센서가 판 뒤쪽(-x)에 있으면 법선도 -x. 후진 도킹은 판을 등진다
  tetra_docking::LineSegment segment;
  segment.start = {0.0, -0.3};
  segment.end = {0.0, 0.3};
  LineDockOffset offset;
  offset.distance = 0.4;
  offset.backwards = true;
  const PlanarPose dock = dockPoseFromLine(segment, {-1.0, 0.2}, offset);
  EXPECT_NEAR(dock.x, -0.4, 1e-9);
  EXPECT_NEAR(dock.y, 0.0, 1e-9);
  EXPECT_NEAR(std::abs(dock.yaw), M_PI, 1e-9);
}

TEST(LineDock, PicksCandidateNearestToReferenceWithinGate)
{
  const std::vector<PlanarPose> candidates{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.4, 0.0, 2.0}};
  EXPECT_EQ(closestLineDock(candidates, {0.9, 0.1, 0.1}, 0.5, 0.6), 1);
  // 방향이 크게 다른 후보는 가까워도 고르지 않는다
  EXPECT_EQ(closestLineDock(candidates, {0.4, 0.0, 0.0}, 0.45, 0.6), 0);
  EXPECT_EQ(closestLineDock(candidates, {5.0, 5.0, 0.0}, 0.5, 0.6), -1);
}

TEST(LineDock, BlendWrapsAngles)
{
  const PlanarPose blended = blendPose({0.0, 0.0, 3.1}, {1.0, 0.0, -3.1}, 0.5);
  EXPECT_NEAR(blended.x, 0.5, 1e-9);
  EXPECT_NEAR(std::abs(blended.yaw), M_PI, 0.01);
}
