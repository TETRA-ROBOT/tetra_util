// 태그 탐색 계산과 상태 (src/tag_search_plan.cpp). 실제 회전 명령은 tag_search.cpp 가 이 결과를 그대로 낸다
#include <algorithm>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"
#include "tetra_docking/tag_search_plan.hpp"

using tetra_docking::SearchStepCommand;
using tetra_docking::TagSearchState;
using tetra_docking::centeringVelocity;
using tetra_docking::kCenteredBearing;
using tetra_docking::kSearchAngleTolerance;
using tetra_docking::kSearchStepCount;
using tetra_docking::planSearchStep;
using tetra_docking::decideLostTag;
using tetra_docking::LostTagAction;

namespace
{
// M 의 설정 (navigation_m.yaml): 좌우 0.35 rad, 0.05 rad/s
constexpr double kAngle = 0.35;
constexpr double kSpeed = 0.05;
constexpr double kControlPeriod = 0.05;

// 로봇이 낸 속도대로 정확히 돈다고 보고 탐색을 끝까지 돌린다. 지나간 방향(시작 방향 기준)의 최댓값·최솟값을 돌려준다
struct SweepResult
{
  double max_offset{0.0};
  double min_offset{0.0};
  double final_offset{0.0};
  int cycles{0};
};

SweepResult runSweep(double origin_yaw)
{
  SweepResult result;
  double yaw = origin_yaw;
  int step = 0;
  while (step < kSearchStepCount && result.cycles < 100000) {
    const SearchStepCommand command = planSearchStep(yaw, origin_yaw, step, kAngle, kSpeed);
    yaw += command.angular_velocity * kControlPeriod;
    step = command.next_step;
    const double offset = std::remainder(yaw - origin_yaw, 2.0 * M_PI);
    result.max_offset = std::max(result.max_offset, offset);
    result.min_offset = std::min(result.min_offset, offset);
    result.final_offset = offset;
    ++result.cycles;
  }
  return result;
}
}  // namespace

TEST(PlanSearchStep, TurnsLeftFirstTowardsThePositiveAngle)
{
  const SearchStepCommand command = planSearchStep(0.0, 0.0, 0, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(command.angular_velocity, kSpeed);
  EXPECT_EQ(command.next_step, 0);
}

TEST(PlanSearchStep, StopsOneCycleAndMovesOnWhenTheTargetIsReached)
{
  const SearchStepCommand command = planSearchStep(kAngle - kSearchAngleTolerance / 2.0, 0.0, 0, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(command.angular_velocity, 0.0);
  EXPECT_EQ(command.next_step, 1);
}

TEST(PlanSearchStep, KeepsTurningJustOutsideTheTolerance)
{
  const SearchStepCommand command = planSearchStep(kAngle - kSearchAngleTolerance * 1.5, 0.0, 0, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(command.angular_velocity, kSpeed);
  EXPECT_EQ(command.next_step, 0);
}

TEST(PlanSearchStep, SecondStepTurnsRightToTheNegativeAngle)
{
  const SearchStepCommand command = planSearchStep(kAngle, 0.0, 1, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(command.angular_velocity, -kSpeed);
  EXPECT_EQ(command.next_step, 1);
}

TEST(PlanSearchStep, LastStepReturnsToTheStartHeadingAndFinishes)
{
  const SearchStepCommand turning = planSearchStep(-kAngle, 0.0, 2, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(turning.angular_velocity, kSpeed);
  EXPECT_EQ(turning.next_step, 2);

  const SearchStepCommand done = planSearchStep(0.001, 0.0, 2, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(done.angular_velocity, 0.0);
  EXPECT_EQ(done.next_step, kSearchStepCount);
}

TEST(PlanSearchStep, FullSweepGoesLeftThenRightThenBackToTheStart)
{
  const SweepResult sweep = runSweep(0.3);
  EXPECT_NEAR(sweep.max_offset, kAngle, kSearchAngleTolerance);
  EXPECT_NEAR(sweep.min_offset, -kAngle, kSearchAngleTolerance);
  EXPECT_NEAR(sweep.final_offset, 0.0, kSearchAngleTolerance);
  // 0.35 + 0.70 + 0.35 rad 을 0.05 rad/s 로 돈다: 28 초 = 560 주기 남짓
  EXPECT_GT(sweep.cycles, 500);
  EXPECT_LT(sweep.cycles, 620);
}

// 로봇이 +-pi 근처를 보고 있어도(지도 왼쪽을 보는 도크) 가까운 쪽으로 돈다
TEST(PlanSearchStep, FullSweepWorksAcrossThePiBoundary)
{
  const SweepResult sweep = runSweep(M_PI - 0.1);
  EXPECT_NEAR(sweep.max_offset, kAngle, kSearchAngleTolerance);
  EXPECT_NEAR(sweep.min_offset, -kAngle, kSearchAngleTolerance);
  EXPECT_NEAR(sweep.final_offset, 0.0, kSearchAngleTolerance);
}

TEST(PlanSearchStep, TurnsTheShortWayWhenYawWrapsAround)
{
  // 시작 방향 3.1 rad, 지금 -3.1 rad: 목표(3.1 + 0.35)까지 왼쪽으로 0.27 rad 남았다 (오른쪽으로 6 rad 이 아니다)
  const SearchStepCommand command = planSearchStep(-3.1, 3.1, 0, kAngle, kSpeed);
  EXPECT_DOUBLE_EQ(command.angular_velocity, kSpeed);
}

TEST(CenteringVelocity, NoTurnWhenTheTagIsNearTheImageCentre)
{
  EXPECT_FALSE(centeringVelocity(0.0, 1.0, kSpeed).has_value());
  EXPECT_FALSE(centeringVelocity(kCenteredBearing * 0.99, 1.0, kSpeed).has_value());
  EXPECT_FALSE(centeringVelocity(-kCenteredBearing * 0.99, 1.0, kSpeed).has_value());
}

TEST(CenteringVelocity, TurnsClockwiseWhenTheTagIsOnTheRightOfTheImage)
{
  const auto velocity = centeringVelocity(0.2, 1.0, kSpeed);
  ASSERT_TRUE(velocity.has_value());
  EXPECT_DOUBLE_EQ(*velocity, -kSpeed);
}

TEST(CenteringVelocity, TurnsCounterClockwiseWhenTheTagIsOnTheLeftOfTheImage)
{
  const auto velocity = centeringVelocity(-0.2, 1.0, kSpeed);
  ASSERT_TRUE(velocity.has_value());
  EXPECT_DOUBLE_EQ(*velocity, kSpeed);
}

TEST(CenteringVelocity, UsesBearingNotDistance)
{
  // 같은 0.2 m 옆이라도 3 m 앞이면 중앙 안(0.067), 1 m 앞이면 밖(0.2)
  EXPECT_FALSE(centeringVelocity(0.2, 3.0, kSpeed).has_value());
  EXPECT_TRUE(centeringVelocity(0.2, 1.0, kSpeed).has_value());
}

TEST(CenteringVelocity, IgnoresATagBehindTheCamera)
{
  EXPECT_FALSE(centeringVelocity(0.5, 0.0, kSpeed).has_value());
  EXPECT_FALSE(centeringVelocity(0.5, -1.0, kSpeed).has_value());
}

// 2026-11-16 회귀: 탐색·yaw 고정을 끈 모델(EDU, MH, SM)이 "멈춰서 확인"을 거쳐 도킹이 실패할 수 있었다
TEST(TagSearchState, ModelsWithSearchAndYawLockOffSkipTheStillConfirmation)
{
  TagSearchState state;
  state.reset();
  ASSERT_FALSE(state.seen());
  EXPECT_FALSE(state.needsConfirmation(false, false));
}

TEST(TagSearchState, ConfirmationIsNeededWhenEitherFeatureIsOn)
{
  TagSearchState state;
  state.reset();
  EXPECT_TRUE(state.needsConfirmation(true, false));
  EXPECT_TRUE(state.needsConfirmation(false, true));
  EXPECT_TRUE(state.needsConfirmation(true, true));
}

TEST(TagSearchState, NoConfirmationOnceTheTagWasSeenThisDocking)
{
  TagSearchState state;
  state.reset();
  state.markSeen();
  EXPECT_FALSE(state.needsConfirmation(true, true));
}

// 도킹을 시작하기 전에는(지난 도킹 뒤, 또는 처음) 탐색하지 않는다
TEST(TagSearchState, DoesNotSearchBeforeADockingStarts)
{
  const TagSearchState state;
  EXPECT_TRUE(state.seen());
  EXPECT_FALSE(state.active());
  EXPECT_FALSE(state.needsConfirmation(true, true));
}

TEST(TagSearchState, ResetStartsANewSearchFromTheFirstStep)
{
  TagSearchState state;
  state.reset();
  state.beginSweep(1.2);
  state.advanceTo(kSearchStepCount);
  ASSERT_TRUE(state.sweepFinished());

  state.reset();
  EXPECT_FALSE(state.seen());
  EXPECT_FALSE(state.active());
  EXPECT_EQ(state.step(), 0);
  EXPECT_FALSE(state.sweepFinished());
}

TEST(TagSearchState, BeginSweepRemembersTheStartHeading)
{
  TagSearchState state;
  state.reset();
  state.beginSweep(-2.5);
  EXPECT_TRUE(state.active());
  EXPECT_DOUBLE_EQ(state.originYaw(), -2.5);
}

TEST(TagSearchState, SeeingTheTagEndsTheSearchButKeepsTheSweepProgress)
{
  TagSearchState state;
  state.reset();
  state.beginSweep(0.0);
  state.advanceTo(1);
  state.markSeen();
  EXPECT_TRUE(state.seen());
  EXPECT_FALSE(state.active());
  EXPECT_EQ(state.step(), 1);
}

// 접근 중 태그를 놓쳤을 때 (실기 MH 2026-11-18: 도크 0.53 m 앞에서 놓쳐 904)
TEST(DecideLostTag, FinishesBlindWhenCloseEnough)
{
  EXPECT_EQ(decideLostTag(0.20, 0.5, 0.25, 8.0, 1.0, 4.0), LostTagAction::kBlind);
}

TEST(DecideLostTag, TurnsTowardTheLastTagWhenLostFartherOut)
{
  EXPECT_EQ(decideLostTag(0.53, 0.5, 0.25, 8.0, 1.0, 4.0), LostTagAction::kReacquire);
}

TEST(DecideLostTag, GivesUpWhenTheTagStaysHidden)
{
  EXPECT_EQ(decideLostTag(0.53, 4.5, 0.25, 8.0, 1.0, 4.0), LostTagAction::kFail);
}

TEST(DecideLostTag, DoesNotDriveBlindFromFarAway)
{
  EXPECT_EQ(decideLostTag(1.4, 0.5, 0.25, 8.0, 1.0, 4.0), LostTagAction::kFail);
}

TEST(DecideLostTag, KeepsTheOldBehaviourWhenReacquireIsOff)
{
  EXPECT_EQ(decideLostTag(0.53, 0.5, 0.25, 8.0, 0.0, 4.0), LostTagAction::kFail);
  EXPECT_EQ(decideLostTag(0.20, 9.0, 0.25, 8.0, 1.0, 4.0), LostTagAction::kFail);
}

// 계속 진입(lost_tag_continue): 확인한 도크면 오래 가려져도 마지막 자세로 들어간다
TEST(DecideLostTag, KeepsGoingToTheConfirmedDockWithoutTimeLimit)
{
  EXPECT_EQ(decideLostTag(0.53, 20.0, 0.25, 8.0, 1.0, 4.0, true), LostTagAction::kReacquire);
  EXPECT_EQ(decideLostTag(0.20, 20.0, 0.25, 8.0, 1.0, 4.0, true), LostTagAction::kBlind);
}

// 사용자 2026-12-22: 처음에 마커를 봤으면 충전기는 그 자리에 있다. reacquire_distance(0.8 m) 밖에서 놓쳐도 버리지 않는다
TEST(DecideLostTag, KeepGoingIgnoresTheReacquireDistance)
{
  EXPECT_EQ(decideLostTag(1.4, 0.5, 0.25, 8.0, 1.0, 4.0, true), LostTagAction::kReacquire);
  EXPECT_EQ(decideLostTag(1.4, 0.5, 0.25, 8.0, 0.0, 4.0, true), LostTagAction::kReacquire);
}

TEST(DecideLostTag, KeepGoingStillRefusesFarAway)
{
  EXPECT_EQ(decideLostTag(2.5, 0.5, 0.25, 8.0, 1.0, 4.0, true), LostTagAction::kFail);
}

// 놓친 마커: 한 번 서서 다시 보고, 도크 바로 앞(마커가 너무 가까운 구간)에서는 서지 않는다
TEST(LostTagPause, PausesOncePerLossOutsideTheBlindZone)
{
  EXPECT_TRUE(tetra_docking::shouldPauseForLostTag(0, false, 0.6, 0.25));
  EXPECT_FALSE(tetra_docking::shouldPauseForLostTag(0, true, 0.6, 0.25));
  EXPECT_FALSE(tetra_docking::shouldPauseForLostTag(0, false, 0.2, 0.25));
  EXPECT_FALSE(tetra_docking::shouldPauseForLostTag(tetra_docking::kLostTagPausesPerDocking, false, 0.6, 0.25));
}

TEST(LostTagCreep, TargetStaysJustAheadAndNeverPastTheDock)
{
  EXPECT_DOUBLE_EQ(tetra_docking::creepTargetDepth(-0.60, 0.05), -0.55);
  EXPECT_DOUBLE_EQ(tetra_docking::creepTargetDepth(-0.03, 0.05), 0.0);
  EXPECT_DOUBLE_EQ(tetra_docking::creepTargetDepth(0.02, 0.05), 0.0);
  // 축 부호가 반대인 도크(뒤로 도킹)도 도크 쪽으로 당긴다
  EXPECT_DOUBLE_EQ(tetra_docking::creepTargetDepth(0.60, 0.05), 0.55);
}

// 재시도 제자리 접근 (canRetryInPlace). M 실기 2026-11-19: staging 0.7 m 보다 0.1 m 멀리 서 있다가 첫 접근이 실패해,
// staging 이 로봇 바로 뒤에 잡히고 전진 복귀가 30 초 안에 끝나지 않았다
TEST(CanRetryInPlace, RetriesFromJustBeyondStaging)
{
  tetra_docking::ApproachLineOffset offset{0.80, 0.0, 0.2};
  EXPECT_TRUE(tetra_docking::canRetryInPlace(offset, 0.70, kAngle));
}

TEST(CanRetryInPlace, BacksOffWhenCloserThanStaging)
{
  // 접근 도중 태그를 놓친 경우: staging 이 앞이라 물러나 넓게 다시 본다
  tetra_docking::ApproachLineOffset offset{0.50, 0.0, 0.0};
  EXPECT_FALSE(tetra_docking::canRetryInPlace(offset, 0.70, kAngle));
}

TEST(CanRetryInPlace, RejectsFarOffAxisOrTurnedAway)
{
  EXPECT_FALSE(tetra_docking::canRetryInPlace({0.95, 0.0, 0.0}, 0.70, kAngle));
  EXPECT_FALSE(tetra_docking::canRetryInPlace({0.75, 0.15, 0.0}, 0.70, kAngle));
  EXPECT_FALSE(tetra_docking::canRetryInPlace({0.75, 0.0, -0.5}, 0.70, kAngle));
}

namespace
{
constexpr double kLookStep = 0.175;
constexpr double kLookTime = 0.8;

struct LookSweep
{
  std::vector<double> looks;  // 서서 본 방향 (시작 방향 기준 rad)
  double seconds{0.0};
};

// searchForTag 와 같은 순서로 탐색을 끝까지 돌린다
LookSweep runLookSweep(double search_angle, double speed)
{
  LookSweep result;
  tetra_docking::SearchLook look;
  double yaw = 0.0;
  int step = 0;
  while (step < kSearchStepCount && result.seconds < 200.0) {
    const SearchStepCommand command = planSearchStep(yaw, 0.0, step, search_angle, speed);
    if (!look.looking(result.seconds) && look.due(yaw, command.angular_velocity == 0.0, kLookStep)) {
      look.begin(yaw, result.seconds, kLookTime);
      result.looks.push_back(yaw);
    }
    if (!look.looking(result.seconds)) {
      yaw += command.angular_velocity * kControlPeriod;
      step = command.next_step;
    }
    result.seconds += kControlPeriod;
  }
  return result;
}
}  // namespace

// 모델마다 (각도, 속도, initial_perception_timeout): 서서 보는 시간을 더해도 탐색이 시간 안에 끝난다
TEST(SearchLook, SweepWithLooksFinishesInsideThePerceptionTimeoutOfEveryModel)
{
  const double models[][3] = {{0.6, 0.1, 45.0}, {0.35, 0.05, 55.0}, {0.5, 0.05, 50.0}};
  for (const auto & model : models) {
    EXPECT_LT(runLookSweep(model[0], model[1]).seconds, model[2] - 2.0) << "angle " << model[0];
  }
}

TEST(SearchLook, LooksFirstThenEveryStepAndNotAgainOnTheWayBack)
{
  const LookSweep sweep = runLookSweep(0.6, 0.1);
  ASSERT_EQ(sweep.looks.size(), 7u);
  EXPECT_DOUBLE_EQ(sweep.looks[0], 0.0);
  std::vector<double> sorted = sweep.looks;
  std::sort(sorted.begin(), sorted.end());
  for (size_t i = 1; i < sorted.size(); ++i) {
    EXPECT_GT(sorted[i] - sorted[i - 1], kLookStep * 0.45);
    EXPECT_LT(sorted[i] - sorted[i - 1], kLookStep + 0.02);
  }
}

TEST(SearchLook, LooksAtTheTurnPointWhenItIsWellPastTheLastLook)
{
  tetra_docking::SearchLook look;
  look.begin(0.0, 0.0, kLookTime);
  EXPECT_FALSE(look.due(0.1, false, kLookStep));
  EXPECT_TRUE(look.due(0.1, true, kLookStep));
  EXPECT_FALSE(look.due(0.05, true, kLookStep));
}

TEST(SearchLook, StandsForTheLookTimeAndResetForgets)
{
  tetra_docking::SearchLook look;
  look.begin(0.0, 10.0, kLookTime);
  EXPECT_TRUE(look.looking(10.7));
  EXPECT_FALSE(look.looking(10.9));
  look.reset();
  EXPECT_FALSE(look.looking(10.1));
  EXPECT_TRUE(look.due(0.0, false, kLookStep));
}

TEST(DetectionStall, CountsTimeSinceTheLastNewDetectionNotItsAge)
{
  tetra_docking::DetectionStall stall;
  EXPECT_FALSE(stall.stalled(1, 100.0, 0.4));
  EXPECT_FALSE(stall.stalled(1, 100.3, 0.4));
  EXPECT_TRUE(stall.stalled(1, 100.5, 0.4));
  EXPECT_FALSE(stall.stalled(2, 100.6, 0.4));
}

// 가운데 맞추기만 하다 놓치면 기준 방향을 아직 안 잡은 것이다. 예전에는 active 만 봐 0 rad 을 기준으로 돌았다
TEST(TagSearchState, CenteringAloneDoesNotCountAsAStartedSweep)
{
  TagSearchState state;
  state.reset();
  state.markActive();
  EXPECT_FALSE(state.sweepStarted());
  state.beginSweep(1.0);
  EXPECT_TRUE(state.sweepStarted());
  state.reset();
  EXPECT_FALSE(state.sweepStarted());
}
