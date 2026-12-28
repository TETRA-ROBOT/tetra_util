#include <gtest/gtest.h>

#include "tetra_docking/contact_memory.hpp"

using tetra_docking::ContactMemory;

namespace
{
constexpr int64_t kMs = 1000000;
constexpr int64_t kStart = 1000 * kMs;
}  // namespace

// 실기 M 2026-12-28 14:25: 충전기에서 나온 뒤 다시 도킹을 시작할 때 지난 접점 기억으로 후진 명령이 나갔다
TEST(ContactMemory, NextDockingForgetsTheLastContact)
{
  ContactMemory memory;
  memory.note(kStart);
  int64_t now = kStart;
  for (; now < kStart + 4000 * kMs; now += 20 * kMs) {
    EXPECT_FALSE(memory.isStale(now));
  }
  EXPECT_TRUE(memory.isStale(now + 38000 * kMs));
}

// 접점 기다림(최대 12 s) 동안 이어서 불리면 끊긴 뒤에도 기억이 남아 다시 앉힌다
TEST(ContactMemory, StaysDuringTheSameDocking)
{
  ContactMemory memory;
  memory.note(kStart);
  for (int64_t now = kStart; now < kStart + 12000 * kMs; now += 100 * kMs) {
    EXPECT_FALSE(memory.isStale(now));
  }
}

// 첫 주기에 바로 붙으면 isCharging 은 오래전에 불렸어도 기억은 방금 것이다
TEST(ContactMemory, FreshContactAfterALongPause)
{
  ContactMemory memory;
  EXPECT_FALSE(memory.isStale(kStart));
  memory.note(kStart + 30000 * kMs);
  EXPECT_FALSE(memory.isStale(kStart + 30020 * kMs));
}

TEST(ContactMemory, NothingToForgetAtFirst)
{
  ContactMemory memory;
  EXPECT_FALSE(memory.isStale(kStart));
}
