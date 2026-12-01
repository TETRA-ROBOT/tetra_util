#include <gtest/gtest.h>

#include <cmath>

#include "tetra_grid_mapper/log_odds_grid.hpp"

using tetra_grid_mapper::GridParams;
using tetra_grid_mapper::LogOddsGrid;

TEST(LogOddsGrid, RayClearsPathAndMarksWall)
{
  LogOddsGrid grid{GridParams{}};
  for (int i = 0; i < 3; ++i) {grid.insertRay(0.0, 0.0, 2.0, 0.0, true);}
  EXPECT_LT(grid.occupancyAt(1.0, 0.0), 25);   // 지나간 칸은 비었다
  EXPECT_GT(grid.occupancyAt(2.01, 0.0), 65);  // 닿은 칸은 벽이다
  EXPECT_EQ(grid.occupancyAt(3.0, 0.0), -1);   // 벽 뒤는 모른다
}

TEST(LogOddsGrid, NoReturnClearsWithoutWall)
{
  LogOddsGrid grid{GridParams{}};
  for (int i = 0; i < 3; ++i) {grid.insertRay(0.0, 0.0, 0.0, 3.0, false);}
  EXPECT_LT(grid.occupancyAt(0.0, 1.5), 25);
  EXPECT_EQ(grid.occupancyAt(0.0, 3.01), -1);
}

TEST(LogOddsGrid, GrowingKeepsEarlierCells)
{
  LogOddsGrid grid{GridParams{}};
  for (int i = 0; i < 3; ++i) {grid.insertRay(0.0, 0.0, 1.0, 0.0, true);}
  const int before = grid.occupancyAt(1.01, 0.0);
  // 여백(10 m)을 넘는 곳까지 빔을 그려 지도를 왼쪽·아래로 넓힌다
  grid.insertRay(0.0, 0.0, -25.0, -25.0, true);
  EXPECT_EQ(grid.occupancyAt(1.01, 0.0), before);
  EXPECT_GT(grid.occupancyAt(-24.99, -24.99), 50);
}

TEST(LogOddsGrid, PassingPersonIsClearedAgain)
{
  LogOddsGrid grid{GridParams{}};
  // 사람이 잠깐 서 있던 자리 (벽으로 찍힘) 를 이후 빔이 여러 번 지나가면 다시 빈 곳이 된다
  for (int i = 0; i < 3; ++i) {grid.insertRay(0.0, 0.0, 1.0, 0.0, true);}
  for (int i = 0; i < 10; ++i) {grid.insertRay(0.0, 0.0, 3.0, 0.0, true);}
  EXPECT_LT(grid.occupancyAt(1.01, 0.0), 25);
}

TEST(LogOddsGrid, FarJumpDoesNotGrowBeyondMaxExtent)
{
  GridParams params;
  params.max_extent = 100.0;
  LogOddsGrid grid{params};
  EXPECT_TRUE(grid.insertRay(0.0, 0.0, 2.0, 0.0, true));
  const int width = grid.width();
  // SLAM 이 발산해 자세가 5 km 밖으로 튀었다. 예전에는 그곳까지 지도를 늘리다 메모리가 바닥났다
  EXPECT_FALSE(grid.insertRay(5000.0, 0.0, 5002.0, 0.0, true));
  EXPECT_FALSE(grid.insertRay(1e12, 1e12, 1e12 + 1.0, 1e12, true));  // int 칸 번호를 넘는 좌표
  EXPECT_FALSE(grid.insertRay(0.0, 0.0, std::nan(""), 0.0, true));
  EXPECT_EQ(grid.width(), width);
  EXPECT_EQ(grid.occupancyAt(1e12, 1e12), -1);
  // 한도 안에서는 여전히 넓힌다 (여백은 한도에 맞춰 줄인다)
  EXPECT_TRUE(grid.insertRay(0.0, 0.0, 80.0, 0.0, true));
  EXPECT_LE(grid.width() * params.resolution, params.max_extent + 1e-9);
  EXPECT_GT(grid.occupancyAt(80.01, 0.0), 50);
  EXPECT_FALSE(grid.canContain(-30.0, 0.0, 80.0, 1.0));
}
