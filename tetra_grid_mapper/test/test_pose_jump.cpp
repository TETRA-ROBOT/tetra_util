#include <gtest/gtest.h>

#include <cmath>

#include "tetra_grid_mapper/pose_jump.hpp"

using tetra_grid_mapper::isPoseJump;
using tetra_grid_mapper::Pose2;
using tetra_grid_mapper::PoseJumpLimits;

TEST(PoseJump, NormalDrivingAndLoopClosureAreAccepted)
{
  const PoseJumpLimits limits;
  // 1 m/s 로 0.1 s
  EXPECT_FALSE(isPoseJump({0.0, 0.0, 0.0}, {0.1, 0.0, 0.05}, 0.1, limits));
  // 루프 클로저가 map→odom 을 0.6 m·10° 옮겼다
  EXPECT_FALSE(isPoseJump({0.0, 0.0, 0.0}, {0.6, 0.0, 0.17}, 0.1, limits));
  // 스캔이 한동안 안 들어왔다가 (5 s) 그동안 움직인 만큼 떨어져 있다
  EXPECT_FALSE(isPoseJump({0.0, 0.0, 0.0}, {5.0, 0.0, 1.0}, 5.0, limits));
  // -pi 와 +pi 근처는 거의 같은 방향이다
  EXPECT_FALSE(isPoseJump({0.0, 0.0, 3.1}, {0.0, 0.0, -3.1}, 0.1, limits));
}

TEST(PoseJump, DivergedSlamIsRejected)
{
  const PoseJumpLimits limits;
  EXPECT_TRUE(isPoseJump({0.0, 0.0, 0.0}, {30.0, -12.0, 0.0}, 0.1, limits));
  EXPECT_TRUE(isPoseJump({0.0, 0.0, 0.0}, {0.0, 0.0, 1.5}, 0.1, limits));
  EXPECT_TRUE(isPoseJump({0.0, 0.0, 0.0}, {std::nan(""), 0.0, 0.0}, 0.1, limits));
  // 시간이 되감겨도(시뮬레이션 재시작) 허용 폭이 음수가 되지 않는다
  EXPECT_FALSE(isPoseJump({0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}, -3.0, limits));
}
