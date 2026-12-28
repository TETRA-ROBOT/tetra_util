#include <gtest/gtest.h>

#include "tetra_docking/contact_hold.hpp"

using tetra_docking::ContactHold;
using tetra_docking::ContactHoldParams;
using tetra_docking::fitHoldToTimeout;

namespace
{
constexpr double kStep = 0.02;  // 도킹 서버 50 Hz

ContactHold fourSeconds()
{
  ContactHoldParams params;
  params.hold = 4.0;
  return ContactHold(params);
}

// from 부터 to 전까지 같은 접점 값으로 부른다. @returns 처음 true 가 된 시각, 없으면 -1
double feed(ContactHold & hold, double from, double to, bool contact)
{
  double first = -1.0;
  for (int i = 0; from + i * kStep < to - 1e-9; ++i) {
    const double t = from + i * kStep;
    if (hold.step(t, contact) && first < 0.0) {
      first = t;
    }
  }
  return first;
}
}  // namespace

TEST(ContactHold, NeedsFourSecondsOfContact)
{
  ContactHold hold = fourSeconds();
  EXPECT_LT(feed(hold, 0.0, 3.9, true), 0.0);
  EXPECT_NEAR(feed(hold, 3.9, 5.0, true), 4.0, kStep + 1e-6);
}

// 실기 M 2026-12-28 12:13: 접점이 약 2 초 만에 끊겼다. 성공이 아니어야 하고, 다시 붙으면 처음부터 센다
TEST(ContactHold, DropStartsOver)
{
  ContactHold hold = fourSeconds();
  EXPECT_LT(feed(hold, 0.0, 2.0, true), 0.0);
  EXPECT_LT(feed(hold, 2.0, 3.0, false), 0.0);
  EXPECT_FALSE(hold.counting());
  EXPECT_NEAR(feed(hold, 3.0, 8.0, true), 7.0, kStep + 1e-6);
}

// 보드 값이 한두 번 튀는 것(5 -> 1 -> 5)은 끊긴 것이 아니다. 튄 순간에는 성공도 아니다
TEST(ContactHold, ShortGlitchKeepsCounting)
{
  ContactHold hold = fourSeconds();
  feed(hold, 0.0, 2.0, true);
  EXPECT_LT(feed(hold, 2.0, 2.08, false), 0.0);
  EXPECT_NEAR(feed(hold, 2.08, 6.0, true), 4.0, kStep + 1e-6);
  EXPECT_FALSE(hold.step(6.0, false));
}

// 지난 도킹에서 센 시간을 다음 도킹이 이어 쓰지 않는다
TEST(ContactHold, NewDockingStartsOver)
{
  ContactHold hold = fourSeconds();
  feed(hold, 0.0, 3.5, true);
  EXPECT_FALSE(hold.step(60.0, true));
  EXPECT_NEAR(feed(hold, 60.02, 66.0, true), 64.0, kStep + 1e-6);
}

// 끊김 경고는 이 도킹에서 끊겼을 때만 낸다. 새 도킹의 첫 호출이 지난 도킹 시간을 지우는 것은 끊김이 아니다 (실기 M 2026-12-28 14:25)
TEST(ContactHold, ReportsOnlyDropsOfThisDocking)
{
  ContactHold hold = fourSeconds();
  feed(hold, 0.0, 2.0, true);
  double dropped = -1.0;
  for (double t = 2.0; t < 3.0; t += kStep) {
    hold.step(t, false);
    if (hold.droppedAfter() >= 0.0) {
      EXPECT_LT(dropped, 0.0) << "한 번만 알린다";
      dropped = hold.droppedAfter();
    }
  }
  EXPECT_NEAR(dropped, 2.0, 2 * kStep);

  feed(hold, 3.0, 8.0, true);
  hold.step(60.0, false);
  EXPECT_LT(hold.droppedAfter(), 0.0);
  EXPECT_FALSE(hold.counting());
}

TEST(ContactHold, ZeroHoldAcceptsAtOnce)
{
  ContactHold hold;
  EXPECT_FALSE(hold.step(0.0, false));
  EXPECT_TRUE(hold.step(0.02, true));
}

TEST(ContactHold, FitsInWaitChargeTimeout)
{
  EXPECT_DOUBLE_EQ(fitHoldToTimeout(4.0, 12.0), 4.0);
  EXPECT_DOUBLE_EQ(fitHoldToTimeout(4.0, 4.0), 3.0);
  EXPECT_DOUBLE_EQ(fitHoldToTimeout(4.0, 0.5), 0.0);
  EXPECT_DOUBLE_EQ(fitHoldToTimeout(4.0, 0.0), 4.0);
  EXPECT_DOUBLE_EQ(fitHoldToTimeout(0.0, 12.0), 0.0);
}
