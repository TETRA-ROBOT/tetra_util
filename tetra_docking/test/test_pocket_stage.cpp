#include <gtest/gtest.h>

#include "tetra_docking/pocket_stage.hpp"

using tetra_docking::PocketPose;
using tetra_docking::RectFootprint;

namespace
{
// M 작업대 (navigation_m.yaml lift_docking_server)
const RectFootprint kM{0.219575, -0.3955, 0.245};
constexpr double kInsert = 0.39;
constexpr double kWindow = 0.15;
constexpr double kWidth = 0.58;
constexpr double kLeg = 0.59;
}

TEST(PocketStage, FinalPushStartsInsideTheBumperWindow)
{
  // 실기 2026-12-16: 앞면이 벽(입구 + 0.59)에 닿기 직전 = base 깊이 약 0.37
  EXPECT_TRUE(tetra_docking::inFinalPocketPush(PocketPose{0.37, -0.03, 0.0}, kInsert, kWindow));
  EXPECT_TRUE(tetra_docking::inFinalPocketPush(PocketPose{0.25, 0.0, 0.0}, kInsert, kWindow));
  // 다리 사이를 지나는 중은 아직 기다린다
  EXPECT_FALSE(tetra_docking::inFinalPocketPush(PocketPose{0.20, 0.0, 0.0}, kInsert, kWindow));
  // 범퍼 접촉이 꺼져 있으면(창 0) 끝까지 여유 검사를 한다
  EXPECT_FALSE(tetra_docking::inFinalPocketPush(PocketPose{0.38, 0.0, 0.0}, kInsert, 0.0));
}

TEST(PocketStage, InsideOnlyWhenTheFrontPassedTheEntrance)
{
  EXPECT_TRUE(tetra_docking::robotInsidePocket(PocketPose{0.37, -0.03, 0.02}, kM, kWidth, kLeg));
  // 실패해 입구 근처에 선 자리: 앞 끝 5 cm 들어감
  EXPECT_TRUE(tetra_docking::robotInsidePocket(PocketPose{-0.17, 0.0, 0.0}, kM, kWidth, kLeg));
  // 입구 앞 정렬 자리 (앞 끝이 입구 0.30 m 앞)
  EXPECT_FALSE(tetra_docking::robotInsidePocket(PocketPose{-0.52, 0.0, 0.0}, kM, kWidth, kLeg));
}

TEST(PocketStage, NotInsideBesideOrBeyondThePort)
{
  EXPECT_FALSE(tetra_docking::robotInsidePocket(PocketPose{0.2, 0.35, 0.0}, kM, kWidth, kLeg));
  EXPECT_FALSE(tetra_docking::robotInsidePocket(PocketPose{0.7, 0.0, 0.0}, kM, kWidth, kLeg));
}
