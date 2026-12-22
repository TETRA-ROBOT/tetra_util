#pragma once

// 들어가는 동안 뒤 벽·다리로 작업대 축 따라가기 (마커 작업대 도킹, marker_pocket_center). ROS 없이 테스트한다 (test/test_axis_follow.cpp)
//
// 실기 H 2026-12-22 17:00: 입구 앞에서 벽·다리로 축을 재 곧게(odom 으로 -1.2 도) 들어갔는데, 도킹을 마친 스캔에서는 양쪽 다리가
// 로봇에 대해 -7 도였다(벽도 +7 도, AMCL +8 도). IMU(iAHRS)는 0.3 도/s 쯤 느린 회전을 센서 안에서 영점으로 흡수해
// (멈춘 뒤 -0.3 도/s 로 10 초 동안 거꾸로 나왔다) EKF 방향이 실제 회전을 놓쳤고, 제어기는 그 방향을 믿고 계속 돌았다.
// 축을 odom 에 한 번 고정하면 odom 방향이 틀어지는 만큼 비뚤게 선다. 들어가는 동안에도 스캔마다 벽·다리를 지금 odom 에서 다시 재
// 축(도크 자세)을 옮기면 라이다가 실제 작업대에 맞춰 준다. 언도킹도 서서 한 번 다시 재 그 축으로 나온다.

#include <algorithm>
#include <cmath>

#include "tetra_docking/marker_wall.hpp"
#include "tetra_docking/pocket_detection.hpp"

namespace tetra_docking
{

struct AxisFollowParams
{
  /** 한 번 잰 값이 지금 축과 이보다 더 다르면 다른 선분을 본 것으로 보고 버린다 */
  double max_yaw{0.10};
  double max_lateral{0.06};
  double max_depth{0.06};
  /** 잰 차이 중 이만큼만 옮긴다 (스캔마다 평활) */
  double gain{0.3};
};

struct AxisCorrection
{
  bool accepted{false};
  /** 지금 도크 자세 기준으로 옮길 양 (먼저 yaw 로 돌리고, 돌린 축에서 depth·lateral) */
  double depth{0.0};
  double lateral{0.0};
  double yaw{0.0};
};

/** 도크 자세 기준 프레임에서 잰 벽 가운데까지의 축 방향 깊이 (벽 법선 방향으로 투영) */
inline double wallDepth(const WallHeading & wall)
{
  return wall.middle.x * std::cos(wall.offset) + wall.middle.y * std::sin(wall.offset);
}

/**
 * @param wall 지금 도크 자세를 기준으로 잰 뒤 벽 (wallHeading)
 * @param center 같은 스캔의 다리 사이 가운데 (못 찾으면 좌우는 그대로)
 * @param wall_gap 도크 자세에서 벽까지 유지할 깊이 (축을 고정할 때 잰 값)
 */
inline AxisCorrection axisCorrection(
  const WallHeading & wall, const PocketCenter & center, double wall_gap, const AxisFollowParams & params)
{
  AxisCorrection out;
  if (!wall.found) {
    return out;
  }
  const double yaw = wall.offset;
  const double lateral = center.found ? center.lateral : 0.0;
  const double depth = wallDepth(wall) - wall_gap;
  if (std::abs(yaw) > params.max_yaw || std::abs(lateral) > params.max_lateral || std::abs(depth) > params.max_depth) {
    return out;
  }
  const double gain = std::clamp(params.gain, 0.0, 1.0);
  out.accepted = true;
  out.yaw = gain * yaw;
  out.lateral = gain * lateral;
  out.depth = gain * depth;
  return out;
}

/** 도크 자세에 보정을 적용한다 */
inline PocketPose applyAxisCorrection(const PocketPose & dock, const AxisCorrection & c)
{
  const PocketPose turned = composePose(dock, PocketPose{0.0, 0.0, c.yaw});
  return composePose(turned, PocketPose{c.depth, c.lateral, 0.0});
}

}  // namespace tetra_docking
