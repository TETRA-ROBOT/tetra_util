#pragma once

// 작업대 도크를 카메라 마커(AprilTag·ArUco·AR 태그)로 찾을 때의 마지막 구간 판단. ROS 없이 테스트한다 (test/test_marker_guide.cpp)
//
// 마커는 작업대 안쪽 끝 벽에 붙어 있어 들어갈수록 카메라에 가까워진다. 가까우면 화면보다 커져 일부만 보이거나 놓치고,
// 일부만 보인 마커는 자세가 틀어진 채로 나온다 (H 작업대: 도크 자리에서 카메라–마커 약 0.15 m, 20 cm 마커).
// 그래서 (1) 마커가 trust_distance 보다 가까우면 새 검출을 쓰지 않고 그 전에 본 도크 자세로 들어가고,
// (2) 다리·벽 사이에 들어가 라이다로 양옆이 모두 보이면 두 여유가 같아지게 도크 자세를 옆으로 옮겨 가운데로 들어간다.
// 앞쪽은 범퍼 접촉(bumper_contact.hpp)이 도착을 본다.

#include <algorithm>
#include <cmath>
#include <optional>

#include "tetra_docking/pocket_detection.hpp"

namespace tetra_docking
{

struct MarkerGuideParams
{
  /// 로봇(base)과 마커 사이 평면 거리가 이보다 가까우면 새 검출을 쓰지 않는다 (m). 0 이하면 끔 (예전 동작)
  double trust_distance{0.0};
  /// 양옆 여유로 가운데 맞추기를 켤지
  bool center{false};
  /// 외곽 옆면에서 이 거리 안의 점만 양옆 벽으로 본다 (m)
  double side_reach{0.35};
  /// 로봇이 도크 자세에서 축 방향으로 이보다 가까울 때만 맞춘다 (m). 작업대 밖에서 옆 물체를 벽으로 보지 않게
  double center_distance{1.2};
  /// 마커 자세에서 옆으로 옮기는 최대 거리 (m)
  double max_shift{0.10};
  /// 한 주기 평활 계수 (0~1)
  double filter_coef{0.3};
  /// 로봇이 도크 방향에서 이보다 많이 돌아 있으면 맞추지 않는다 (rad): 옆 여유 차이가 위치가 아니라 각도 때문일 수 있다
  double max_yaw_error{0.26};
};

/// 새 마커 검출을 쓸지. 거리를 모르면(NaN) 쓴다
inline bool markerTrusted(double base_to_marker_distance, const MarkerGuideParams & params)
{
  if (params.trust_distance <= 0.0 || !std::isfinite(base_to_marker_distance)) {
    return true;
  }
  return base_to_marker_distance >= params.trust_distance;
}

/**
 * 양옆 여유로 구한 도크 자세의 옆 이동량.
 * @param clearance 로봇 외곽에서 양옆·앞 장애물까지 (footprintClearance, 로봇 프레임)
 * @param robot_in_dock 도크 자세 프레임에서 로봇 (x 도크 앞쪽 +, 도크에 닿기 전이면 음수, y 도크 왼쪽 +)
 * @returns 도크 자세를 도크 왼쪽(+)으로 옮길 거리. 양옆이 다 보이지 않거나 조건 밖이면 없음
 */
inline std::optional<double> centeringShift(
  const SideClearance & clearance, const PocketPose & robot_in_dock, const MarkerGuideParams & params)
{
  if (!params.center || !std::isfinite(clearance.left) || !std::isfinite(clearance.right)) {
    return std::nullopt;
  }
  if (-robot_in_dock.x > params.center_distance || std::abs(robot_in_dock.yaw) > params.max_yaw_error) {
    return std::nullopt;
  }
  // 왼쪽이 더 넓으면 가운데는 로봇 왼쪽에 있다. 로봇이 도크와 나란하다고 보고 로봇 옆 이동을 도크 옆 이동으로 쓴다
  const double center_from_robot = 0.5 * (clearance.left - clearance.right);
  const double shift = robot_in_dock.y + center_from_robot;
  return std::clamp(shift, -params.max_shift, params.max_shift);
}

/// 평활: 처음 값은 그대로, 이후는 filter_coef 만큼 따라간다. 결과도 max_shift 안
inline double filterShift(std::optional<double> previous, double measured, const MarkerGuideParams & params)
{
  const double next = previous ? *previous + params.filter_coef * (measured - *previous) : measured;
  return std::clamp(next, -params.max_shift, params.max_shift);
}

}  // namespace tetra_docking
