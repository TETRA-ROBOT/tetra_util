#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "tetra_docking/pocket_detection.hpp"

using tetra_docking::composePose;
using tetra_docking::detectPocket;
using tetra_docking::entryPoseClear;
using tetra_docking::footprintClearance;
using tetra_docking::invertPose;
using tetra_docking::PocketParams;
using tetra_docking::PocketPose;
using tetra_docking::pocketScanStale;
using tetra_docking::Point2;
using tetra_docking::RectFootprint;

namespace
{

PocketParams params()
{
  PocketParams p;
  p.inner_width = 1.0;
  p.leg_length = 1.0;
  return p;
}

/** 입구 자세 entrance 인 ㄷ 자 포트의 다리 안쪽 면 점 (안쪽 끝 벽 포함) */
std::vector<Point2> pocketScan(const PocketPose & entrance, double width, double length, double step = 0.02)
{
  std::vector<Point2> local;
  for (double u = 0.0; u <= length + 1e-9; u += step) {
    local.push_back({u, width / 2});
    local.push_back({u, -width / 2});
  }
  for (double v = -width / 2; v <= width / 2 + 1e-9; v += step) {
    local.push_back({length, v});
  }
  std::vector<Point2> out;
  for (const auto & p : local) {
    const auto q = composePose(entrance, PocketPose{p.x, p.y, 0.0});
    out.push_back({q.x, q.y});
  }
  return out;
}

}  // namespace

TEST(PocketDetection, FindsEntranceOfStraightPocket)
{
  const PocketPose truth{1.2, 0.03, 0.05};
  const auto scan = pocketScan(truth, 1.0, 1.0);
  const auto result = detectPocket(scan, PocketPose{1.15, -0.05, 0.0}, params());
  ASSERT_TRUE(result.found) << result.reason;
  EXPECT_NEAR(result.entrance.x, truth.x, 0.02);
  EXPECT_NEAR(result.entrance.y, truth.y, 0.01);
  EXPECT_NEAR(result.entrance.yaw, truth.yaw, 0.01);
  EXPECT_NEAR(result.width, 1.0, 0.01);
}

TEST(PocketDetection, RejectsGapOfWrongWidth)
{
  const auto scan = pocketScan(PocketPose{1.0, 0.0, 0.0}, 1.2, 1.0);
  const auto result = detectPocket(scan, PocketPose{1.0, 0.0, 0.0}, params());
  EXPECT_FALSE(result.found);
}

TEST(PocketDetection, NeedsBothLegs)
{
  std::vector<Point2> scan;
  for (double u = 0.0; u <= 1.0; u += 0.02) {
    scan.push_back({1.0 + u, 0.5});
  }
  const auto result = detectPocket(scan, PocketPose{1.0, 0.0, 0.0}, params());
  EXPECT_FALSE(result.found);
  EXPECT_EQ(result.right_points, 0);
}

TEST(PocketDetection, IgnoresFloorSpeckInFrontOfLeg)
{
  const PocketPose truth{1.0, 0.0, 0.0};
  auto scan = pocketScan(truth, 1.0, 1.0);
  scan.push_back({0.9, 0.5});
  const auto result = detectPocket(scan, truth, params());
  ASSERT_TRUE(result.found);
  EXPECT_NEAR(result.entrance.x, 1.0, 0.03);
}

TEST(PocketDetection, WorksFromInsideThePocket)
{
  // 로봇이 이미 반쯤 들어가 입구가 로봇 뒤(base_link x < 0)에 있다
  const PocketPose truth{-0.3, 0.01, -0.02};
  const auto scan = pocketScan(truth, 1.0, 1.0);
  const auto result = detectPocket(scan, truth, params());
  ASSERT_TRUE(result.found) << result.reason;
  EXPECT_NEAR(result.entrance.y, 0.01, 0.01);
}

/** 앞만 보는 라이다(M 전방 SICK +-124도)가 다리 사이에서 보는 점: 다리는 from_u 부터, 안쪽 끝 벽은 다 보인다 */
static std::vector<Point2> frontOnlyScan(const PocketPose & entrance, double width, double length, double from_u)
{
  std::vector<Point2> out;
  for (const auto & p : pocketScan(entrance, width, length)) {
    const auto local = composePose(invertPose(entrance), PocketPose{p.x, p.y, 0.0});
    if (local.x >= from_u - 1e-9) {
      out.push_back(p);
    }
  }
  return out;
}

TEST(PocketDetection, BackWallKeepsEntranceWhenLegEndsAreOutOfView)
{
  // M 작업대 실측(2026-12-14): 안쪽 폭 0.58 m, 다리 0.59 m. 다리 앞 끝은 이미 라이다 시야 뒤라 다리 점은 입구 0.32 m 안쪽부터만 보인다
  PocketParams p;
  p.inner_width = 0.58;
  p.leg_length = 0.59;
  // 보이는 다리가 짧아 M 은 다리 최소 길이를 줄여 쓴다 (navigation_m.yaml pocket_min_leg_span)
  p.min_leg_span = 0.15;
  const PocketPose truth{0.0, 0.0, 0.0};
  const auto scan = frontOnlyScan(truth, 0.58, 0.59, 0.32);

  // 다리 앞 끝 기준이면 사전 입구 근처에 다리 점이 없어 못 찾거나, 보이는 첫 점을 입구로 잡아 0.3 m 깊어진다
  // (이 문제 때문에 back_wall 을 만들었다)
  const auto by_legs = detectPocket(scan, truth, p);
  EXPECT_TRUE(!by_legs.found || by_legs.entrance.x > 0.25) << by_legs.entrance.x;

  p.reference_back_wall = true;
  const auto by_wall = detectPocket(scan, PocketPose{0.05, 0.02, 0.03}, p);
  ASSERT_TRUE(by_wall.found) << by_wall.reason;
  EXPECT_NEAR(by_wall.entrance.x, truth.x, 0.01);
  EXPECT_NEAR(by_wall.entrance.y, truth.y, 0.01);
  EXPECT_NEAR(by_wall.entrance.yaw, truth.yaw, 0.01);
}

TEST(PocketDetection, BackWallFollowsTurnedPocketFromStaging)
{
  PocketParams p;
  p.inner_width = 0.58;
  p.leg_length = 0.59;
  p.reference_back_wall = true;
  const PocketPose truth{0.7, -0.04, 0.06};
  const auto result = detectPocket(pocketScan(truth, 0.58, 0.59), PocketPose{0.75, 0.0, 0.0}, p);
  ASSERT_TRUE(result.found) << result.reason;
  EXPECT_NEAR(result.entrance.x, truth.x, 0.01);
  EXPECT_NEAR(result.entrance.y, truth.y, 0.01);
  EXPECT_NEAR(result.entrance.yaw, truth.yaw, 0.01);
}

// 실기 M 2026-12-15: staging 에서 다리 앞 끝의 로봇 쪽 가로 면(다리 바깥으로 15 cm)이 다리 띠에 들어가
// 한쪽 다리 직선만 7° 기울어 'legs are not parallel' 로 10 초 동안 못 찾았다. 사전 자세도 옆 7.5 cm·7° 어긋나 있었다
TEST(PocketDetection, BackWallIgnoresLegFrontFacesFromStaging)
{
  PocketParams p;
  p.inner_width = 0.58;
  p.leg_length = 0.59;
  p.reference_back_wall = true;
  p.band_half_width = 0.06;
  p.min_leg_span = 0.15;
  p.max_width_error = 0.05;
  const PocketPose truth{0.76, -0.09, -0.12};
  auto scan = pocketScan(truth, 0.58, 0.59);
  for (double d = 0.0; d <= 0.15 + 1e-9; d += 0.01) {
    for (const double v : {0.29 + d, -0.29 - d}) {
      const auto q = composePose(truth, PocketPose{-0.02, v, 0.0});
      scan.push_back({q.x, q.y});
    }
  }
  const auto result = detectPocket(scan, PocketPose{0.77, -0.015, 0.0}, p);
  ASSERT_TRUE(result.found) << result.reason;
  EXPECT_NEAR(result.entrance.x, truth.x, 0.02);
  EXPECT_NEAR(result.entrance.y, truth.y, 0.02);
  EXPECT_NEAR(result.entrance.yaw, truth.yaw, 0.02);
}

TEST(PocketDetection, BackWallMissingIsNotFound)
{
  PocketParams p;
  p.inner_width = 0.58;
  p.leg_length = 0.59;
  p.reference_back_wall = true;
  std::vector<Point2> legs_only;
  for (double u = 0.0; u <= 0.59; u += 0.02) {
    legs_only.push_back({u, 0.29});
    legs_only.push_back({u, -0.29});
  }
  const auto result = detectPocket(legs_only, PocketPose{}, p);
  EXPECT_FALSE(result.found);
  EXPECT_EQ(result.reason, "back wall not seen");
}

TEST(PocketClearance, MeasuresGapToLegsBesideTheRobot)
{
  RectFootprint fp{0.4, -0.5, 0.4};
  std::vector<Point2> scan{{0.0, 0.47}, {0.1, -0.45}, {0.6, 0.0}, {2.0, 0.0}};
  const auto c = footprintClearance(scan, fp, 0.3, 0.5);
  EXPECT_NEAR(c.left, 0.07, 1e-9);
  EXPECT_NEAR(c.right, 0.05, 1e-9);
  EXPECT_NEAR(c.front, 0.2, 1e-9);
}

TEST(PocketEntry, RejectsRobotOffsetBeforeEnteringLegs)
{
  RectFootprint fp{0.4, -0.5, 0.4};
  // 입구 0.45 m 앞, 가운데: 아직 입구를 넘지 않아 통과
  EXPECT_TRUE(entryPoseClear(PocketPose{-0.45, 0.0, 0.0}, fp, 1.0, 0.05, 0.03));
  // 앞 끝이 입구를 넘는 자리에서 옆으로 8 cm 틀어짐: 여유 0.1 - 0.08 = 2 cm < 5 cm 라 거부
  EXPECT_FALSE(entryPoseClear(PocketPose{-0.38, 0.08, 0.0}, fp, 1.0, 0.05, 0.03));
  // 가운데지만 비스듬함: 앞 모서리가 다리 쪽으로 나간다
  EXPECT_FALSE(entryPoseClear(PocketPose{-0.3, 0.0, 0.15}, fp, 1.0, 0.05, 0.03));
  // 안쪽 깊이 곧게 들어와 있음
  EXPECT_TRUE(entryPoseClear(PocketPose{0.6, 0.01, 0.01}, fp, 1.0, 0.05, 0.03));
}

TEST(PocketPoseMath, InverseUndoesCompose)
{
  const PocketPose a{1.0, -2.0, 0.7};
  const PocketPose b{0.3, 0.4, -0.2};
  const auto back = composePose(invertPose(a), composePose(a, b));
  EXPECT_NEAR(back.x, b.x, 1e-9);
  EXPECT_NEAR(back.y, b.y, 1e-9);
  EXPECT_NEAR(back.yaw, b.yaw, 1e-9);
}

TEST(PocketScan, StaleScanBetweenLegsStopsTheRobot)
{
  const double inf = std::numeric_limits<double>::infinity();
  // 입구를 넘은 뒤(앞 끝 +0.2 m) 0.5 s 동안 새 스캔이 없으면 멈춘다
  EXPECT_TRUE(pocketScanStale(0.2, 0.10, 0.5, 0.3));
  EXPECT_FALSE(pocketScanStale(0.2, 0.10, 0.1, 0.3));
  // 입구 바로 앞(여유 검사를 시작하는 0.10 m 안)부터 본다. costmap 충돌 검사가 꺼지는 곳과 같다
  EXPECT_TRUE(pocketScanStale(-0.05, 0.10, 0.5, 0.3));
  // 입구에서 멀면 보지 않는다 (pocket_lost_timeout·costmap 검사가 맡는다)
  EXPECT_FALSE(pocketScanStale(-0.5, 0.10, 0.5, 0.3));
  // 스캔을 한 번도 못 받았거나 시간 계산이 깨졌으면 끊긴 것으로 본다
  EXPECT_TRUE(pocketScanStale(0.2, 0.10, inf, 0.3));
  EXPECT_TRUE(pocketScanStale(0.2, 0.10, std::nan(""), 0.3));
}
