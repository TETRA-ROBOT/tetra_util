// SLAM 자세가 물리적으로 불가능하게 튀었는지 본다. ROS 를 모르는 순수 계산 (test/test_pose_jump.cpp).
// SLAM 이 발산하면 map→odom 이 한 주기에 수 m~수 km 씩 뛴다. 그 자세로 빔을 그리면 지도가 망가지고, 멀리 튀면 지도를 그곳까지
// 늘리다 메모리가 바닥난다. 루프 클로저 보정(보통 1 m 안)은 받아야 하므로 이웃한 두 스캔 사이만 비교한다.
#ifndef TETRA_GRID_MAPPER__POSE_JUMP_HPP_
#define TETRA_GRID_MAPPER__POSE_JUMP_HPP_

namespace tetra_grid_mapper
{

struct Pose2
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

struct PoseJumpLimits
{
  // 두 스캔 사이 허용 이동 = max_jump + max_speed * 시간 (m). max_jump 는 루프 클로저 보정을 받는 몫이다
  double max_jump = 1.0;
  double max_speed = 2.0;
  // 두 스캔 사이 허용 회전 = max_yaw_jump + max_yaw_rate * 시간 (rad)
  double max_yaw_jump = 0.5;
  double max_yaw_rate = 2.0;
};

// previous 에서 dt 초 뒤 current 로 간 것이 limits 를 넘으면 true. dt 가 음수(시간이 되감김)면 0 으로 본다
bool isPoseJump(const Pose2 & previous, const Pose2 & current, double dt, const PoseJumpLimits & limits);

}  // namespace tetra_grid_mapper

#endif  // TETRA_GRID_MAPPER__POSE_JUMP_HPP_
