// 리프트 포트 입구 앞 정렬 계산 (src/pocket_align_plan.cpp). M 작업대 값: 앞 끝 0.22 m, 정렬 자리 앞 끝이 입구 0.30 m 앞
#include <gtest/gtest.h>

#include <cmath>

#include "tetra_docking/direct_staging_plan.hpp"
#include "tetra_docking/pocket_align_plan.hpp"

using tetra_docking::PocketAlignParams;
using tetra_docking::PocketPose;

namespace
{
PocketAlignParams mParams()
{
  PocketAlignParams params;
  params.front = 0.22;
  params.approach_distance = 0.30;
  return params;
}
}  // namespace

TEST(PocketAlignPlan, FarRobotDrivesForwardOntoTheAxis)
{
  // 실기 M 2026-12-15 처럼 staging 이 축에서 10 cm 옆
  const auto target = tetra_docking::pocketAlignTarget({-0.81, 0.10, 0.05}, mParams());
  EXPECT_NEAR(target.x, -0.52, 1e-9);
  EXPECT_DOUBLE_EQ(target.y, 0.0);
  EXPECT_DOUBLE_EQ(target.yaw, 0.0);
  EXPECT_FALSE(tetra_docking::shouldReverseToTarget({-0.81, 0.10, 0.05}, {target.x, target.y, target.yaw}, 0.008));
}

TEST(PocketAlignPlan, CloseRobotBacksOffInsteadOfSidestepping)
{
  // 지난 실기처럼 앞 끝이 입구 0.25 m 앞(정렬 자리보다 안쪽)이면 옆으로 가지 않고 축 위 뒤쪽으로 물러난다
  const PocketPose robot{-0.47, 0.075, 0.0};
  const auto target = tetra_docking::pocketAlignTarget(robot, mParams());
  EXPECT_NEAR(target.x, -0.77, 1e-9);
  EXPECT_DOUBLE_EQ(target.y, 0.0);
  EXPECT_TRUE(tetra_docking::shouldReverseToTarget({robot.x, robot.y, robot.yaw}, {target.x, target.y, target.yaw}, 0.008));
  // 정렬 자리 바로 뒤에 2 cm 어긋나 섰을 때도 물러나 앞으로 갈 거리를 만든다
  const auto retry = tetra_docking::pocketAlignTarget({-0.55, 0.02, 0.0}, mParams());
  EXPECT_NEAR(retry.x, -0.80, 1e-9);
}

TEST(PocketAlignPlan, AcceptsOnlySmallOffsets)
{
  const auto params = mParams();
  EXPECT_TRUE(tetra_docking::pocketAligned({-0.52, 0.015, 0.02}, params));
  EXPECT_FALSE(tetra_docking::pocketAligned({-0.52, 0.025, 0.0}, params));
  EXPECT_FALSE(tetra_docking::pocketAligned({-0.52, 0.0, -0.04}, params));
  EXPECT_TRUE(tetra_docking::pocketAligned({-0.52, 0.0, 2.0 * M_PI - 0.01}, params));
}

TEST(PocketAlignPlan, DoesNotAlignOnceTheFrontIsAtTheEntrance)
{
  EXPECT_TRUE(tetra_docking::canAlignBeforeEntry({-0.52, 0.0, 0.0}, 0.22, 0.02));
  EXPECT_FALSE(tetra_docking::canAlignBeforeEntry({-0.23, 0.0, 0.0}, 0.22, 0.02));
  EXPECT_FALSE(tetra_docking::canAlignBeforeEntry({0.1, 0.0, 0.0}, 0.22, 0.02));
}

TEST(PocketAlignPlan, DirectDriveEndsOnTheAxisWithinTolerance)
{
  // 정렬 자리까지 planDirectStagingStep 을 이상적인 차동 구동으로 몰아 끝 자세가 받아들이는 허용 안인지 본다
  const auto params = mParams();
  tetra_docking::DirectStagingLimits limits;
  limits.xy_tolerance = 0.008;
  limits.yaw_tolerance = 0.012;
  limits.linear_speed = 0.08;
  limits.angular_speed = 0.3;
  for (const PocketPose start : {PocketPose{-0.81, 0.10, 0.05}, PocketPose{-0.47, -0.08, -0.1}, PocketPose{-1.0, -0.12, 0.2}}) {
    tetra_docking::Pose2d robot{start.x, start.y, start.yaw};
    const auto t = tetra_docking::pocketAlignTarget(start, params);
    const tetra_docking::Pose2d target{t.x, t.y, t.yaw};
    const bool reverse = tetra_docking::shouldReverseToTarget(robot, target, limits.xy_tolerance);
    auto phase = tetra_docking::DirectStagingPhase::kTurnToPath;
    const double dt = 0.02;
    for (int i = 0; i < 5000 && phase != tetra_docking::DirectStagingPhase::kArrived; ++i) {
      const auto cmd = tetra_docking::planDirectStagingStep(robot, target, phase, reverse, limits);
      phase = cmd.next_phase;
      robot.yaw += cmd.angular * dt;
      robot.x += cmd.linear * std::cos(robot.yaw) * dt;
      robot.y += cmd.linear * std::sin(robot.yaw) * dt;
    }
    ASSERT_EQ(phase, tetra_docking::DirectStagingPhase::kArrived);
    EXPECT_TRUE(tetra_docking::pocketAligned({robot.x, robot.y, robot.yaw}, params))
      << "start (" << start.x << ", " << start.y << ") ended at y " << robot.y << " yaw " << robot.yaw;
    EXPECT_TRUE(tetra_docking::canAlignBeforeEntry({robot.x, robot.y, robot.yaw}, params.front, 0.2));
  }
}

TEST(PocketAlignPlan, RetriesInPlaceOnlyBeforeTheEntranceNearTheAxis)
{
  // 실기 H 2026-12-22 12:41: 정렬 3 번 뒤 앞 끝이 입구 0.55 m 앞, 축에서 2.7 cm, 1.4 도
  const double front = 0.434;
  const auto retry = [front](const PocketPose & robot) {
      return tetra_docking::canRetryBeforeEntry(robot, front, 0.02, 1.2, 0.15, 0.15);
    };
  EXPECT_TRUE(retry({-0.984, -0.027, 0.024}));
  // 이미 다리 사이에 들어갔으면 staging 으로 나간다
  EXPECT_FALSE(retry({-0.40, 0.0, 0.0}));
  // 축에서 멀거나 틀어졌으면 staging 으로 간다
  EXPECT_FALSE(retry({-0.984, 0.20, 0.0}));
  EXPECT_FALSE(retry({-0.984, 0.0, 0.3}));
  // 너무 멀면 staging 으로 간다
  EXPECT_FALSE(retry({-2.0, 0.0, 0.0}));
}

TEST(PocketAlignPlan, ProgressNeedsARealMoveOrTurn)
{
  const PocketPose from{-0.9, 0.01, 0.010};
  EXPECT_FALSE(tetra_docking::alignProgressed(from, {-0.899, 0.01, 0.012}, 0.003, 0.005));
  EXPECT_TRUE(tetra_docking::alignProgressed(from, {-0.895, 0.01, 0.010}, 0.003, 0.005));
  EXPECT_TRUE(tetra_docking::alignProgressed(from, {-0.9, 0.01, 0.020}, 0.003, 0.005));
}
