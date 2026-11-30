// staging 직접 주행 계산 (src/direct_staging_plan.cpp). 실제 속도 명령은 direct_staging.cpp 가 이 결과를 그대로 낸다
#include <cmath>

#include "gtest/gtest.h"
#include "tetra_docking/direct_staging_plan.hpp"

using tetra_docking::DirectStagingCommand;
using tetra_docking::DirectStagingLimits;
using tetra_docking::DirectStagingPhase;
using tetra_docking::kDirectStagingMaxReverse;
using tetra_docking::planDirectStagingStep;
using tetra_docking::Pose2d;
using tetra_docking::sampleDirectStagingPath;
using tetra_docking::shouldReverseToTarget;

namespace
{
// 도킹 서버 controller_frequency 50 Hz
constexpr double kControlPeriod = 0.02;

// EDU 설정 (navigation_edu.yaml): 축 판정 5 cm, 0.1 rad
DirectStagingLimits eduLimits()
{
  DirectStagingLimits limits;
  limits.linear_speed = 0.15;
  limits.angular_speed = 0.4;
  limits.xy_tolerance = 0.05;
  limits.yaw_tolerance = 0.1;
  return limits;
}

struct DriveResult
{
  Pose2d final_pose;
  bool arrived{false};
  double seconds{0.0};
  double max_linear{0.0};
  double max_angular{0.0};
  double max_yaw_change{0.0};
  bool moved_forward{false};
  bool moved_backward{false};
};

// 로봇이 낸 속도대로 정확히 움직인다고 보고(단순 차동 구동) 도착할 때까지 돌린다
DriveResult runDrive(Pose2d robot, const Pose2d & target, const DirectStagingLimits & limits)
{
  DriveResult result;
  const double start_yaw = robot.yaw;
  const bool reverse = shouldReverseToTarget(robot, target, limits.xy_tolerance);
  DirectStagingPhase phase = DirectStagingPhase::kTurnToPath;
  double linear = 0.0;
  double angular = 0.0;
  for (int cycle = 0; cycle < 6000; ++cycle) {
    const DirectStagingCommand command = planDirectStagingStep(robot, target, phase, reverse, limits);
    phase = command.next_phase;
    if (phase == DirectStagingPhase::kArrived) {
      EXPECT_EQ(command.linear, 0.0);
      EXPECT_EQ(command.angular, 0.0);
      result.arrived = true;
      break;
    }
    // direct_staging.cpp 와 같이 출발 가속을 제한해 낸다
    linear = tetra_docking::rampVelocity(
      linear, command.linear, tetra_docking::kDirectStagingLinearAccel * kControlPeriod);
    angular = tetra_docking::rampVelocity(
      angular, command.angular, tetra_docking::kDirectStagingAngularAccel * kControlPeriod);
    result.max_linear = std::max(result.max_linear, std::abs(linear));
    result.max_angular = std::max(result.max_angular, std::abs(angular));
    result.moved_forward |= linear > 0.0;
    result.moved_backward |= linear < 0.0;
    robot.x += std::cos(robot.yaw) * linear * kControlPeriod;
    robot.y += std::sin(robot.yaw) * linear * kControlPeriod;
    robot.yaw = std::remainder(robot.yaw + angular * kControlPeriod, 2.0 * M_PI);
    result.max_yaw_change = std::max(result.max_yaw_change, std::abs(std::remainder(robot.yaw - start_yaw, 2.0 * M_PI)));
    result.seconds += kControlPeriod;
  }
  result.final_pose = robot;
  return result;
}

void expectAtTarget(const DriveResult & result, const Pose2d & target, const DirectStagingLimits & limits)
{
  ASSERT_TRUE(result.arrived);
  EXPECT_LE(std::hypot(result.final_pose.x - target.x, result.final_pose.y - target.y), limits.xy_tolerance);
  EXPECT_LE(std::abs(std::remainder(result.final_pose.yaw - target.yaw, 2.0 * M_PI)), limits.yaw_tolerance);
  EXPECT_LE(result.max_linear, limits.linear_speed + 1e-9);
  EXPECT_LE(result.max_angular, limits.angular_speed + 1e-9);
}
}  // namespace

// 접근 지점에서 비스듬히 서 있고 staging 이 앞쪽 옆이면: 돌고, 곧게 가고, 도크 쪽으로 돈다
TEST(DirectStagingPlan, DrivesForwardToAStagingPoseAheadAndToTheSide)
{
  const auto limits = eduLimits();
  const Pose2d robot{0.0, 0.0, 0.15};
  const Pose2d target{0.3, -0.12, 0.0};
  const DriveResult result = runDrive(robot, target, limits);
  expectAtTarget(result, target, limits);
  EXPECT_TRUE(result.moved_forward);
  EXPECT_FALSE(result.moved_backward);
  // 0.32 m 와 회전 두 번은 Nav2 계획·도착 판정 없이 몇 초면 끝난다
  EXPECT_LT(result.seconds, 8.0);
}

// EDU: 접근 지점(도크 0.5 m 앞)보다 staging(0.75 m)이 뒤라 반 바퀴 돌지 않고 후진한다
TEST(DirectStagingPlan, BacksUpWhenTheStagingPoseIsJustBehind)
{
  const auto limits = eduLimits();
  const Pose2d robot{0.0, 0.0, 0.05};
  const Pose2d target{-0.25, 0.04, 0.0};
  EXPECT_TRUE(shouldReverseToTarget(robot, target, limits.xy_tolerance));
  const DriveResult result = runDrive(robot, target, limits);
  expectAtTarget(result, target, limits);
  EXPECT_TRUE(result.moved_backward);
  EXPECT_FALSE(result.moved_forward);
  EXPECT_LT(result.max_yaw_change, 0.5);
}

// 멀리 뒤면 후진하지 않는다 (후방 센서가 없는 모델이 있다)
TEST(DirectStagingPlan, TurnsAroundInsteadOfReversingFar)
{
  const auto limits = eduLimits();
  const Pose2d robot{0.0, 0.0, 0.0};
  const Pose2d target{-(kDirectStagingMaxReverse + 0.1), 0.0, 0.0};
  EXPECT_FALSE(shouldReverseToTarget(robot, target, limits.xy_tolerance));
  const DriveResult result = runDrive(robot, target, limits);
  expectAtTarget(result, target, limits);
  EXPECT_FALSE(result.moved_backward);
}

// 후진 도킹(M): staging 방향은 도크를 등진다. 목표 방향이 반대여도 같은 순서로 선다
TEST(DirectStagingPlan, ReachesARearDockingStagingPose)
{
  DirectStagingLimits limits = eduLimits();
  limits.xy_tolerance = 0.02;
  limits.yaw_tolerance = 0.03;
  const Pose2d robot{1.0, 2.0, M_PI - 0.2};
  const Pose2d target{0.8, 2.15, M_PI};
  const DriveResult result = runDrive(robot, target, limits);
  expectAtTarget(result, target, limits);
}

// 자리에는 이미 와 있고 방향만 틀어졌으면 제자리에서만 돈다
TEST(DirectStagingPlan, OnlyRotatesWhenAlreadyInPlace)
{
  const auto limits = eduLimits();
  const Pose2d robot{0.0, 0.0, 0.0};
  const Pose2d target{0.02, 0.01, 0.6};
  const DriveResult result = runDrive(robot, target, limits);
  expectAtTarget(result, target, limits);
  EXPECT_EQ(result.max_linear, 0.0);
}

// 직진 중 미끄러져 목표를 지나쳤으면 되돌아가지 않고 마지막 회전으로 넘어간다
TEST(DirectStagingPlan, StopsDrivingOncePastTheTarget)
{
  const auto limits = eduLimits();
  const Pose2d robot{0.35, 0.0, 0.0};
  const Pose2d target{0.3, 0.0, 0.0};
  const DirectStagingCommand command =
    planDirectStagingStep(robot, target, DirectStagingPhase::kDrive, false, limits);
  EXPECT_EQ(command.linear, 0.0);
  EXPECT_EQ(command.next_phase, DirectStagingPhase::kArrived);
}

// 직진 중 경로에서 크게 틀어지면 서서 다시 돈다
TEST(DirectStagingPlan, RealignsWhenTheHeadingDriftsWhileDriving)
{
  const auto limits = eduLimits();
  const Pose2d robot{0.0, 0.0, 0.6};
  const Pose2d target{0.5, 0.0, 0.0};
  const DirectStagingCommand command =
    planDirectStagingStep(robot, target, DirectStagingPhase::kDrive, false, limits);
  EXPECT_EQ(command.linear, 0.0);
  EXPECT_LT(command.angular, 0.0);
  EXPECT_EQ(command.next_phase, DirectStagingPhase::kTurnToPath);
}

// 충돌 검사 표본: 경로 방향으로 돌기 → 직진 → staging 방향으로 돌기, 끝은 staging 자세
TEST(DirectStagingPlan, SamplesTheWholeRemainingPath)
{
  const Pose2d robot{0.0, 0.0, 0.0};
  const Pose2d target{0.0, 0.4, 0.0};
  const auto path = sampleDirectStagingPath(robot, target, DirectStagingPhase::kTurnToPath, false, 0.05);
  ASSERT_FALSE(path.empty());
  // 왼쪽(+90도)으로 돌고 나서 움직인다
  EXPECT_NEAR(path[0].x, 0.0, 1e-9);
  EXPECT_GT(path[0].yaw, 0.0);
  double max_yaw = 0.0;
  for (const auto & pose : path) {
    max_yaw = std::max(max_yaw, pose.yaw);
  }
  EXPECT_NEAR(max_yaw, M_PI / 2.0, 1e-9);
  EXPECT_NEAR(path.back().x, target.x, 1e-9);
  EXPECT_NEAR(path.back().y, target.y, 1e-9);
  EXPECT_NEAR(path.back().yaw, target.yaw, 1e-9);
  // 0.1 rad · 0.05 m 간격: 16 + 8 + 16
  EXPECT_EQ(path.size(), 40u);
}

// 출발은 가속을 지키고, 멈추거나 줄이는 것은 바로 한다
TEST(DirectStagingPlan, RampsUpButStopsImmediately)
{
  using tetra_docking::rampVelocity;
  EXPECT_DOUBLE_EQ(rampVelocity(0.0, 0.4, 0.02), 0.02);
  EXPECT_DOUBLE_EQ(rampVelocity(0.1, 0.4, 0.02), 0.12);
  EXPECT_DOUBLE_EQ(rampVelocity(-0.1, -0.4, 0.02), -0.12);
  EXPECT_DOUBLE_EQ(rampVelocity(0.3, 0.1, 0.02), 0.1);
  EXPECT_DOUBLE_EQ(rampVelocity(0.3, 0.0, 0.02), 0.0);
  // 반대 방향으로 바꿀 때는 갑자기 뒤집지 않는다
  EXPECT_DOUBLE_EQ(rampVelocity(0.01, -0.4, 0.02), -0.01);
}

// 마지막 회전 단계면 그 자리 회전만 본다
TEST(DirectStagingPlan, SamplesOnlyTheFinalTurnWhenInPlace)
{
  const Pose2d robot{0.0, 0.0, 0.0};
  const Pose2d target{0.02, 0.0, 0.25};
  const auto path = sampleDirectStagingPath(robot, target, DirectStagingPhase::kTurnToHeading, false, 0.05);
  ASSERT_EQ(path.size(), 3u);
  for (const auto & pose : path) {
    EXPECT_NEAR(pose.x, 0.0, 1e-9);
    EXPECT_NEAR(pose.y, 0.0, 1e-9);
  }
  EXPECT_NEAR(path.back().yaw, 0.25, 1e-9);
  EXPECT_TRUE(sampleDirectStagingPath(robot, target, DirectStagingPhase::kArrived, false, 0.05).empty());
}
