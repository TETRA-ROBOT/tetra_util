// 작업대 뒤 벽으로 도크 방향 재기 (src/marker_wall.cpp). 값은 실기 H 2026-12-22 13:30 /scan_merge (로봇 기준, 등록 자세 대신)
#include <gtest/gtest.h>

#include <cmath>

#include "tetra_docking/marker_wall.hpp"

using tetra_docking::LineSegment;
using tetra_docking::WallHeadingParams;

namespace
{
constexpr double kDeg = M_PI / 180.0;

LineSegment segment(double x0, double y0, double x1, double y1)
{
  LineSegment s;
  s.start = {x0, y0};
  s.end = {x1, y1};
  s.points = 40;
  return s;
}
}  // namespace

TEST(MarkerWall, BackWallGivesTheTurnFromTheRegisteredHeading)
{
  // 벽 1.65 m 앞, 오른쪽 끝이 3 cm 가깝다 → 법선 약 -2.1 도. 다리(축과 나란한 선)는 벽이 아니다
  const std::vector<LineSegment> lines{
    segment(0.62, 0.50, 1.07, 0.47), segment(1.65, -0.42, 1.68, 0.41), segment(0.61, -0.55, 0.77, -0.55)};
  const auto wall = tetra_docking::wallHeading(lines, WallHeadingParams{});
  ASSERT_TRUE(wall.found);
  EXPECT_NEAR(wall.offset, std::atan2(-0.03, 0.83), 1e-9);
  EXPECT_NEAR(wall.middle.x, 1.665, 1e-9);
}

TEST(MarkerWall, SegmentDirectionDoesNotFlipTheHeading)
{
  const auto a = tetra_docking::wallHeading({segment(1.65, -0.42, 1.68, 0.41)}, WallHeadingParams{});
  const auto b = tetra_docking::wallHeading({segment(1.68, 0.41, 1.65, -0.42)}, WallHeadingParams{});
  ASSERT_TRUE(a.found && b.found);
  EXPECT_NEAR(a.offset, b.offset, 1e-12);
}

TEST(MarkerWall, SevenDegreesOfAmclErrorIsStillFound)
{
  // 13:15 처럼 등록 방향이 7 도 틀린 축에서 본 벽 (벽이 반시계로 7 도 돌아 보임)
  const double turn = 7.0 * kDeg;
  const auto wall = tetra_docking::wallHeading(
    {segment(1.6 + 0.4 * std::sin(turn), -0.4 * std::cos(turn), 1.6 - 0.4 * std::sin(turn), 0.4 * std::cos(turn))},
    WallHeadingParams{});
  ASSERT_TRUE(wall.found);
  EXPECT_NEAR(wall.offset, turn, 1e-9);
}

TEST(MarkerWall, RejectsShortTiltedBehindOrOffsideLines)
{
  const WallHeadingParams params;
  EXPECT_FALSE(tetra_docking::wallHeading({segment(1.6, -0.15, 1.6, 0.15)}, params).found);   // 짧다
  EXPECT_FALSE(tetra_docking::wallHeading({segment(1.4, -0.4, 1.8, 0.4)}, params).found);     // 27 도 돌았다
  EXPECT_FALSE(tetra_docking::wallHeading({segment(-1.0, -0.4, -1.0, 0.4)}, params).found);   // 뒤
  EXPECT_FALSE(tetra_docking::wallHeading({segment(1.6, 0.6, 1.6, 1.4)}, params).found);      // 옆 벽
}

TEST(MarkerWall, PicksTheLongestWall)
{
  const auto wall = tetra_docking::wallHeading(
    {segment(1.6, -0.25, 1.6, 0.25), segment(1.7, -0.45, 1.72, 0.45)}, WallHeadingParams{});
  ASSERT_TRUE(wall.found);
  EXPECT_NEAR(wall.middle.x, 1.71, 1e-9);
}

using tetra_docking::PocketCenterParams;

TEST(MarkerPocketCenter, LegsGiveTheCentreBetweenThem)
{
  // 실기 H 2026-12-22 14:40 스캔 (등록 자세 기준): 벽 0.57 m 앞, 왼쪽 다리 안쪽 +0.47, 오른쪽 -0.555
  const std::vector<LineSegment> lines{
    segment(0.57, -0.45, 0.57, 0.45), segment(-0.3, 0.469, -0.1, 0.473), segment(-0.2, -0.564, 0.45, -0.549)};
  const auto wall = tetra_docking::wallHeading(lines, WallHeadingParams{});
  ASSERT_TRUE(wall.found);
  PocketCenterParams params;
  const auto center = tetra_docking::pocketCenter(lines, wall, params);
  ASSERT_TRUE(center.found);
  EXPECT_NEAR(center.lateral, -0.043, 0.01);
  EXPECT_NEAR(center.width, 1.03, 0.01);
}

TEST(MarkerPocketCenter, TurnedWallFrameStillCentres)
{
  // 등록 방향이 5 도 틀렸어도 벽 법선 기준으로 잰다: 다리 사이 가운데가 축 위
  const double turn = 5.0 * kDeg;
  auto rot = [&](double x, double y) { return std::pair<double, double>{x * std::cos(turn) - y * std::sin(turn), x * std::sin(turn) + y * std::cos(turn)}; };
  auto seg = [&](double x0, double y0, double x1, double y1) {
      auto a = rot(x0, y0);
      auto b = rot(x1, y1);
      return segment(a.first, a.second, b.first, b.second);
    };
  const std::vector<LineSegment> lines{seg(0.6, -0.45, 0.6, 0.45), seg(-0.4, 0.5, 0.4, 0.5), seg(-0.4, -0.5, 0.4, -0.5)};
  const auto wall = tetra_docking::wallHeading(lines, WallHeadingParams{});
  ASSERT_TRUE(wall.found);
  const auto center = tetra_docking::pocketCenter(lines, wall, PocketCenterParams{});
  ASSERT_TRUE(center.found);
  EXPECT_NEAR(center.lateral, 0.0, 1e-6);
  EXPECT_NEAR(center.width, 1.0, 1e-6);
}

TEST(MarkerPocketCenter, NeedsBothLegsWithTheRightWidth)
{
  const auto wall = tetra_docking::wallHeading({segment(0.6, -0.45, 0.6, 0.45)}, WallHeadingParams{});
  ASSERT_TRUE(wall.found);
  const PocketCenterParams params;
  // 한쪽 다리만
  EXPECT_FALSE(tetra_docking::pocketCenter({segment(0.6, -0.45, 0.6, 0.45), segment(-0.4, 0.5, 0.4, 0.5)}, wall, params).found);
  // 폭이 0.8 m: 다른 물체
  EXPECT_FALSE(tetra_docking::pocketCenter(
    {segment(0.6, -0.45, 0.6, 0.45), segment(-0.4, 0.4, 0.4, 0.4), segment(-0.4, -0.4, 0.4, -0.4)}, wall, params).found);
  // 벽 뒤의 선분은 다리가 아니다
  EXPECT_FALSE(tetra_docking::pocketCenter(
    {segment(0.6, -0.45, 0.6, 0.45), segment(1.0, 0.5, 1.8, 0.5), segment(1.0, -0.5, 1.8, -0.5)}, wall, params).found);
}
