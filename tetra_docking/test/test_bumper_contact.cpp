// 범퍼 접촉 도킹 판단과 범퍼 값 (include/tetra_docking/bumper_contact.hpp)
#include <cmath>

#include "gtest/gtest.h"
#include "tetra_docking/bumper_contact.hpp"

using tetra_docking::BumperContactDecision;
using tetra_docking::BumperContactParams;
using tetra_docking::BumperMonitor;
using tetra_docking::DockAxisOffset;
using tetra_docking::awayFromBumperSign;
using tetra_docking::decideBumperContact;
using tetra_docking::robotInDockAxis;

namespace
{
constexpr int64_t kMs = 1000000;
BumperContactParams params()
{
  return BumperContactParams{};  // window 0.15, overtravel 0.05, hold 0.1, lateral 0.3
}
DockAxisOffset at(double depth, double lateral = 0.0)
{
  return DockAxisOffset{depth, lateral};
}
}  // namespace

TEST(RobotInDockAxis, DepthIsPositiveTowardTheDock)
{
  // 도크 자세가 (1, 0) 에서 +y 를 본다. 로봇이 (1, -0.1) 이면 도크 0.1 m 앞
  const auto axis = robotInDockAxis(1.0, -0.1, 1.0, 0.0, M_PI / 2);
  EXPECT_NEAR(axis.depth, -0.1, 1e-9);
  EXPECT_NEAR(axis.lateral, 0.0, 1e-9);
  const auto beside = robotInDockAxis(0.9, 0.02, 1.0, 0.0, M_PI / 2);
  EXPECT_NEAR(beside.depth, 0.02, 1e-9);
  EXPECT_NEAR(beside.lateral, 0.1, 1e-9);  // 도크 축 왼쪽(-x 쪽)
}

TEST(DecideBumperContact, PressNearTheDockIsDocked)
{
  EXPECT_EQ(decideBumperContact(at(-0.02), 0.2, true, params()), BumperContactDecision::kDocked);
  // 등록 자세보다 조금 깊어도, 조금 앞이어도 (작업대 실제 자리가 등록과 다름)
  EXPECT_EQ(decideBumperContact(at(0.03), 0.2, true, params()), BumperContactDecision::kDocked);
  EXPECT_EQ(decideBumperContact(at(-0.15), 0.2, true, params()), BumperContactDecision::kDocked);
  // 목표 시작의 "이미 도킹됨" 확인에서도 (접근 중이 아님)
  EXPECT_EQ(decideBumperContact(at(0.0), 0.2, false, params()), BumperContactDecision::kDocked);
}

TEST(DecideBumperContact, ShortPressIsNotYetDocked)
{
  EXPECT_EQ(decideBumperContact(at(-0.02), 0.05, true, params()), BumperContactDecision::kKeepApproaching);
  EXPECT_EQ(decideBumperContact(at(-0.02), -1.0, true, params()), BumperContactDecision::kKeepApproaching);
}

TEST(DecideBumperContact, PressFarBeforeTheDockIsSomethingElse)
{
  EXPECT_EQ(decideBumperContact(at(-0.30), 0.2, true, params()), BumperContactDecision::kPressedEarly);
  // 도크 축에서 멀리 옆 (지난 도킹의 기준 자세)
  EXPECT_EQ(decideBumperContact(at(0.0, 0.5), 0.2, false, params()), BumperContactDecision::kPressedEarly);
}

TEST(DecideBumperContact, StopsWhenPastTheDockWithoutPress)
{
  EXPECT_EQ(decideBumperContact(at(0.049), -1.0, true, params()), BumperContactDecision::kKeepApproaching);
  EXPECT_EQ(decideBumperContact(at(0.051), -1.0, true, params()), BumperContactDecision::kOvershot);
  // 접근 중이 아니면(목표 시작·언도킹 확인) 지나침으로 멈추지 않는다
  EXPECT_EQ(decideBumperContact(at(0.2), -1.0, false, params()), BumperContactDecision::kKeepApproaching);
  // 다른 곳(옆)의 지난 기준 자세로는 멈추지 않는다
  EXPECT_EQ(decideBumperContact(at(0.2, 0.5), -1.0, true, params()), BumperContactDecision::kKeepApproaching);
}

TEST(AwayFromBumperSign, BacksAwayFromThePressedSide)
{
  EXPECT_EQ(awayFromBumperSign(0x01), -1.0);  // 앞 범퍼: 후진
  EXPECT_EQ(awayFromBumperSign(0x08), 1.0);   // 뒤 범퍼(M 후진 도킹): 전진
  EXPECT_EQ(awayFromBumperSign(0x02), 0.0);   // 서보 비트는 범퍼가 아니다
}

TEST(BumperMonitor, CountsHowLongTheMaskedBitIsHeld)
{
  BumperMonitor monitor;
  monitor.setMask(0x01);
  EXPECT_LT(monitor.pressedFor(0), 0.0);
  monitor.update(0x02, 100 * kMs);  // 서보 꺼짐만
  EXPECT_LT(monitor.pressedFor(100 * kMs), 0.0);
  EXPECT_FALSE(monitor.pressed(100 * kMs));
  monitor.update(0x03, 133 * kMs);
  monitor.update(0x01, 166 * kMs);
  EXPECT_NEAR(monitor.pressedFor(266 * kMs), 0.133, 1e-9);
  EXPECT_TRUE(monitor.pressed(266 * kMs));
  monitor.update(0x00, 300 * kMs);
  EXPECT_LT(monitor.pressedFor(300 * kMs), 0.0);
}

TEST(BumperMonitor, StaleDataIsNotTrusted)
{
  BumperMonitor monitor;
  monitor.setMask(0x08);
  monitor.update(0x08, 1000 * kMs);
  EXPECT_TRUE(monitor.pressed(1400 * kMs));
  EXPECT_FALSE(monitor.fresh(1600 * kMs));
  EXPECT_FALSE(monitor.pressed(1600 * kMs));
  EXPECT_LT(monitor.pressedFor(1600 * kMs), 0.0);
}

// 실기 M 2026-12-16: 작업대 끝에서 범퍼가 0.1 s 못 되게 눌렸다 풀렸고, 휠 드라이버가 전진을 막아 다시 눌리지 않았다
TEST(DecideBumperContact, ShortTapInsideTheWindowIsDocked)
{
  EXPECT_EQ(decideBumperContact(at(-0.05), -1.0, true, params(), true), BumperContactDecision::kDocked);
  EXPECT_EQ(decideBumperContact(at(0.03), 0.03, true, params(), true), BumperContactDecision::kDocked);
}

TEST(DecideBumperContact, ShortTapOutsideTheWindowIsIgnored)
{
  // 범위 밖·옆 도크의 짧은 눌림은 튐으로 보고 도킹을 멈추지 않는다
  EXPECT_EQ(decideBumperContact(at(-0.30), -1.0, true, params(), true), BumperContactDecision::kKeepApproaching);
  EXPECT_EQ(decideBumperContact(at(0.0, 0.5), -1.0, true, params(), true), BumperContactDecision::kKeepApproaching);
}

TEST(BumperMonitor, RemembersAShortTapForHalfASecond)
{
  BumperMonitor monitor;
  monitor.setMask(0x01);
  monitor.update(0x00, 0);
  EXPECT_FALSE(monitor.tapped(0));
  monitor.update(0x01, 33 * kMs);
  EXPECT_FALSE(monitor.tapped(33 * kMs));  // 아직 눌려 있다: pressedFor 가 답한다
  monitor.update(0x00, 66 * kMs);
  EXPECT_TRUE(monitor.tapped(100 * kMs));
  for (int64_t t = 100; t <= 600; t += 33) {
    monitor.update(0x00, t * kMs);
  }
  EXPECT_FALSE(monitor.tapped(600 * kMs));
}

TEST(BumperMonitor, TapIsNotTrustedWhenDataStops)
{
  BumperMonitor monitor;
  monitor.setMask(0x01);
  monitor.update(0x01, 0);
  monitor.update(0x00, 33 * kMs);
  EXPECT_FALSE(monitor.tapped(600 * kMs));
}
