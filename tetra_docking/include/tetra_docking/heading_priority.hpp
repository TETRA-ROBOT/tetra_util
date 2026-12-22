// 마지막 구간 heading 우선 (순수 계산). 충전 도크 approach_shaping.cpp 와 같은 식을 작업대 도크도 쓴다.
// 도킹 서버 graceful 제어기는 남은 거리에 견준 횡 오차를 k_phi 배 heading 으로 바꿔, 도크 바로 앞의 1 cm 가 5~9 도 꺾임이 된다.
// 그래서 도크 앞 far 부터 목표를 로봇의 지금 횡 위치로 점점 옮겨, near 안에서는 도크 방향만 맞추며 곧게 들어가게 한다.
#ifndef TETRA_DOCKING__HEADING_PRIORITY_HPP_
#define TETRA_DOCKING__HEADING_PRIORITY_HPP_

#include <algorithm>
#include <cmath>

namespace tetra_docking
{

struct HeadingPriorityShift
{
  // 로봇 base 에서 도크 자세까지 도크 축 방향 거리 (도크 앞이면 +)
  double remaining{0.0};
  // 도크 축에서 로봇의 왼쪽 + 횡 위치
  double lateral{0.0};
  // 0 = 그대로, 1 = 목표를 로봇 횡 위치로 다 옮김
  double weight{0.0};
};

/**
 * 도크 자세(dock_x, dock_y, dock_yaw)를 로봇 횡 위치 쪽으로 옮긴다. far <= near 면 끈 것이다.
 * 깊이와 방향은 바꾸지 않는다.
 */
inline HeadingPriorityShift shiftTowardRobotLateral(
  double & dock_x, double & dock_y, double dock_yaw, double robot_x, double robot_y, double near, double far)
{
  HeadingPriorityShift shift;
  if (far <= near) {
    return shift;
  }
  const double dx = robot_x - dock_x;
  const double dy = robot_y - dock_y;
  shift.remaining = -(std::cos(dock_yaw) * dx + std::sin(dock_yaw) * dy);
  shift.lateral = -std::sin(dock_yaw) * dx + std::cos(dock_yaw) * dy;
  shift.weight = std::clamp((far - shift.remaining) / (far - near), 0.0, 1.0);
  dock_x += -std::sin(dock_yaw) * shift.lateral * shift.weight;
  dock_y += std::cos(dock_yaw) * shift.lateral * shift.weight;
  return shift;
}

}  // namespace tetra_docking

#endif  // TETRA_DOCKING__HEADING_PRIORITY_HPP_
