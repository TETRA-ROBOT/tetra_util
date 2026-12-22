// 리프트 포트 입구 앞 정렬의 계산 (include/tetra_docking/pocket_align_plan.hpp)
#include "tetra_docking/pocket_align_plan.hpp"

#include <algorithm>
#include <cmath>

#include "angles/angles.h"

namespace tetra_docking
{

bool canAlignBeforeEntry(const PocketPose & robot_in_pocket, double front, double margin)
{
  // 외곽 앞 꼭짓점 중 더 안쪽 것으로 본다 (틀어져 있으면 한쪽 모서리가 먼저 들어간다)
  const double front_x = robot_in_pocket.x + front * std::cos(robot_in_pocket.yaw);
  return front_x < -margin;
}

bool pocketAligned(const PocketPose & robot_in_pocket, const PocketAlignParams & params)
{
  return std::abs(robot_in_pocket.y) <= params.accept_lateral &&
         std::abs(angles::normalize_angle(robot_in_pocket.yaw)) <= params.accept_yaw;
}

PocketPose pocketAlignTarget(const PocketPose & robot_in_pocket, const PocketAlignParams & params)
{
  const double align_x = -(params.approach_distance + params.front);
  if (robot_in_pocket.x < align_x - params.min_forward_run) {
    return {align_x, 0.0, 0.0};
  }
  return {std::min(align_x, robot_in_pocket.x) - params.back_off, 0.0, 0.0};
}

bool alignProgressed(const PocketPose & from, const PocketPose & now, double min_move, double min_turn)
{
  return std::hypot(now.x - from.x, now.y - from.y) > min_move ||
         std::abs(angles::shortest_angular_distance(from.yaw, now.yaw)) > min_turn;
}

bool canRetryBeforeEntry(
  const PocketPose & robot_in_pocket, double front, double margin, double max_back, double max_lateral, double max_yaw)
{
  const double front_x = robot_in_pocket.x + front * std::cos(robot_in_pocket.yaw);
  return front_x < -margin && front_x >= -max_back && std::abs(robot_in_pocket.y) <= max_lateral &&
         std::abs(angles::normalize_angle(robot_in_pocket.yaw)) <= max_yaw;
}

}  // namespace tetra_docking
