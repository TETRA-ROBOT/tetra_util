// 접점 뒤 범퍼 풀기 상태 기계 (src/contact_settle_plan.cpp)
#include "gtest/gtest.h"
#include "tetra_docking/contact_settle.hpp"

using tetra_docking::ContactSettle;
using tetra_docking::ContactSettleInput;
using tetra_docking::ContactSettleOutput;
using tetra_docking::SettlePhase;
using tetra_docking::SettleResult;

namespace
{
constexpr double kDt = 0.02;  // 도킹 서버 50 Hz

ContactSettleInput input(double t, bool contact, bool pressed, double travel, bool fresh = true)
{
  ContactSettleInput in;
  in.t = t;
  in.contact = contact;
  in.bumper_fresh = fresh;
  in.bumper_pressed = pressed;
  in.travel = travel;
  return in;
}

/** 범퍼가 release_at(m) 에서 풀리고 접점은 lose_at(m) 넘게 물러나면 끊기는 도크를 시뮬레이션한다 */
ContactSettleOutput simulate(ContactSettle & settle, double release_at, double lose_at, double * travel_out = nullptr)
{
  double travel = 0.0;
  ContactSettleOutput out;
  settle.start(0.0);
  for (double t = 0.0; t < 10.0; t += kDt) {
    out = settle.step(input(t, travel < lose_at, travel < release_at, travel));
    if (out.done) {
      break;
    }
    travel += out.speed_away * kDt;
  }
  if (travel_out) {
    *travel_out = travel;
  }
  return out;
}
}  // namespace

TEST(ContactSettle, WaitsForTheWheelsToStopFirst)
{
  ContactSettle settle;
  settle.start(0.0);
  const auto out = settle.step(input(0.1, true, true, 0.0));
  EXPECT_FALSE(out.done);
  EXPECT_EQ(out.speed_away, 0.0);
  EXPECT_EQ(settle.phase(), SettlePhase::kStopping);
}

TEST(ContactSettle, DoesNotMoveWhenTheBumperIsFree)
{
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.0, true, false, 0.0));
  const auto out = settle.step(input(0.31, true, false, 0.0));
  EXPECT_TRUE(out.done);
  EXPECT_EQ(out.result, SettleResult::kNotPressed);
  EXPECT_EQ(out.speed_away, 0.0);
}

TEST(ContactSettle, BacksOffUntilTheBumperReleasesAndKeepsContact)
{
  ContactSettle settle;
  double travel = 0.0;
  const auto out = simulate(settle, 0.008, 0.02, &travel);
  EXPECT_EQ(out.result, SettleResult::kReleased);
  EXPECT_GE(travel, 0.008);
  EXPECT_LT(travel, 0.012);
}

TEST(ContactSettle, GivesUpAtTheBackoffLimit)
{
  ContactSettle settle;
  double travel = 0.0;
  const auto out = simulate(settle, 1.0, 1.0, &travel);
  EXPECT_EQ(out.result, SettleResult::kMaxBackoff);
  EXPECT_LE(travel, settle.params().max_backoff + 0.001);
}

TEST(ContactSettle, MovesBackInWhenContactIsLostAfterRelease)
{
  // 범퍼가 풀린 뒤 서는 사이 접점이 끊겼다 (바퀴가 조금 더 굴렀다)
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.30, true, true, 0.0));
  EXPECT_EQ(settle.phase(), SettlePhase::kBackingOff);
  settle.step(input(0.40, true, false, 0.002));
  EXPECT_EQ(settle.phase(), SettlePhase::kConfirming);
  settle.step(input(0.42, false, false, 0.003));
  settle.step(input(0.53, false, false, 0.003));
  EXPECT_EQ(settle.phase(), SettlePhase::kReturning);
  const auto moving = settle.step(input(0.55, false, false, 0.003));
  EXPECT_LT(moving.speed_away, 0.0);
  const auto out = settle.step(input(0.60, true, false, 0.002));
  EXPECT_TRUE(out.done);
  EXPECT_EQ(out.result, SettleResult::kContactRestored);
}

TEST(ContactSettle, StopsWhenContactIsLostWhileStillPressed)
{
  // 접점이 범퍼보다 얕은 도크: 범퍼가 풀리기 전에 접점이 끊긴다. 휠 드라이버가 눌린 범퍼 쪽(전진)을 막아
  // 되돌아갈 수 없으므로 더 움직이지 않고 끝낸다 (그 도크는 contact_backoff 를 끈다)
  ContactSettle settle;
  double travel = 0.0;
  const auto out = simulate(settle, 0.010, 0.004, &travel);
  EXPECT_EQ(out.result, SettleResult::kPressedAgain);
  EXPECT_EQ(out.speed_away, 0.0);
  EXPECT_LT(travel, 0.008);
}

TEST(ContactSettle, ShortContactFlickerIsIgnored)
{
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.30, true, true, 0.0));
  // 한 주기만 끊긴 접점 (0.1 s 미만)
  const auto out = settle.step(input(0.32, false, true, 0.0004));
  EXPECT_GT(out.speed_away, 0.0);
  EXPECT_EQ(settle.phase(), SettlePhase::kBackingOff);
}

TEST(ContactSettle, StopsWhenTheBumperIsPressedAgainWhileReturning)
{
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.30, true, true, 0.0));
  settle.step(input(0.32, false, true, 0.001));
  settle.step(input(0.45, false, true, 0.003));  // 0.1 s 넘게 끊김 → 되돌아가기
  EXPECT_EQ(settle.phase(), SettlePhase::kReturning);
  const auto out = settle.step(input(0.47, false, true, 0.002));
  EXPECT_TRUE(out.done);
  EXPECT_EQ(out.result, SettleResult::kPressedAgain);
  EXPECT_EQ(out.speed_away, 0.0);
}

TEST(ContactSettle, ReturnStopsPastTheStartingPoint)
{
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.30, true, true, 0.0));
  settle.step(input(0.32, false, false, 0.002));
  settle.step(input(0.50, false, false, 0.002));
  EXPECT_EQ(settle.phase(), SettlePhase::kReturning);
  const auto moving = settle.step(input(0.52, false, false, 0.0));
  EXPECT_LT(moving.speed_away, 0.0);
  const auto out = settle.step(input(0.80, false, false, -0.006));
  EXPECT_EQ(out.result, SettleResult::kReturnLimit);
}

TEST(ContactSettle, StaleBumperDataStopsWithoutMoving)
{
  ContactSettle settle;
  settle.start(0.0);
  const auto out = settle.step(input(0.31, true, true, 0.0, false));
  EXPECT_EQ(out.result, SettleResult::kNoBumperData);
  EXPECT_EQ(out.speed_away, 0.0);
}

TEST(ContactSettle, TimesOut)
{
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.31, true, true, 0.0));
  const auto out = settle.step(input(4.1, true, true, 0.001));  // 바퀴가 안 움직임 (휠 드라이버가 막음 등)
  EXPECT_EQ(out.result, SettleResult::kTimeout);
  EXPECT_EQ(out.speed_away, 0.0);
}

TEST(ContactSettle, AbortEndsWithoutMoving)
{
  ContactSettle settle;
  settle.start(0.0);
  settle.step(input(0.31, true, true, 0.0));
  settle.abort();
  EXPECT_FALSE(settle.active());
  const auto out = settle.step(input(0.33, true, true, 0.0));
  EXPECT_TRUE(out.done);
  EXPECT_EQ(out.result, SettleResult::kAborted);
  EXPECT_EQ(out.speed_away, 0.0);
}
