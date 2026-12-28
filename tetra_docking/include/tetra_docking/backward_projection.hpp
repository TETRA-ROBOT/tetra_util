// 후진 도킹 제어 목표 보정 (순수 계산, test/test_backward_projection.cpp).
//
// Jazzy opennav_docking 1.3.10 docking_server::approachDock 은 제어 목표를 도크 자세에서 0.25 m "너머"로 투영해
// 끝에서 제어 법칙의 atan2 가 튀지 않게 한다. 그런데 dock_backwards 면 목표 방향을 먼저 pi 만큼 뒤집고 그 방향으로 투영해서,
// 목표가 도크 너머가 아니라 로봇 쪽 0.25 m 에 놓인다. 로봇이 도크 0.25 m 앞에 오면 목표와 겹쳐 곡률이 터지고
// graceful 제어 법칙(v = w_bound / curvature)이 직진 속도를 0 으로 만들어 그 자리에서 선다
// (Gazebo M 2026-12-22: 세 번 모두 도크 자세 0.25 m 앞에서 멈춤. Nav2 main 은 투영을 뒤집기 전에 해 고쳐져 있다).
// 플러그인이 도크 축(충전기 안쪽) 방향으로 2 × 0.25 m 깊게 넘기면 서버의 잘못된 투영을 빼고도 앞으로 도킹할 때와 같이
// 도크 0.25 m 너머가 제어 목표가 된다. 도착·접점·범퍼 판정은 플러그인이 따로 가진 도크 자세로 하므로 바뀌지 않는다.
// 언도킹도 같은 판에서 틀린다: 서버가 로봇 자세(후진 도킹이면 충전기를 등진 방향)를 그대로 getStagingPose 에 넘겨
// staging_x_offset(음수)이 충전기 안쪽으로 가고 방향도 반대가 된다 (Gazebo M: 제자리에서 천천히 돌다 언도킹 시간 초과).
// Nav2 main 은 넘기기 전에 yaw 를 pi 뒤집는다 (undockRobot "Make sure that the staging pose is pointing in the same direction").
// Nav2 를 고친 판으로 올리면 두 보정 모두 거꾸로 작용하므로 끈다 (<plugin>.jazzy_backward_fix).
// 고쳐진 판은 1.3.12 부터다. YAML 에 적지 않으면 설치된 판을 보고 스스로 정한다 (backward_fix_version.hpp).
#ifndef TETRA_DOCKING__BACKWARD_PROJECTION_HPP_
#define TETRA_DOCKING__BACKWARD_PROJECTION_HPP_

#include <cmath>

namespace tetra_docking
{

// docking_server.cpp 의 backward_projection (Jazzy 1.3.10 에 상수로 박혀 있다)
constexpr double kServerBackwardProjection = 0.25;

/**
 * 후진 도킹이면 제어 목표를 도크 yaw(충전기 안쪽) 방향으로 2 × kServerBackwardProjection 옮긴다.
 * @param dock_yaw 플러그인이 내는 도크 자세의 yaw. 후진 도킹(M)도 충전기 안쪽을 향한다 (서버가 pi 를 더한다)
 * @returns 옮겼으면 true
 */
inline bool compensateBackwardProjection(double & x, double & y, double dock_yaw, bool dock_backwards)
{
  if (!dock_backwards) {
    return false;
  }
  const double shift = 2.0 * kServerBackwardProjection;
  x += std::cos(dock_yaw) * shift;
  y += std::sin(dock_yaw) * shift;
  return true;
}

/** 후진 도킹 언도킹: 서버가 넘긴 로봇 yaw 를 도크 방향(충전기 안쪽)으로 돌린다. Nav2 main 이 서버에서 하는 일 */
inline double undockDockYaw(double robot_yaw, bool dock_backwards)
{
  return dock_backwards ? robot_yaw + M_PI : robot_yaw;
}

/** 서버가 넘겨받은 목표로 쓰는 제어 목표 (backward 면 뒤집고 투영). 시험에서 서버 계산을 흉내 낸다 */
inline void serverControlTarget(double & x, double & y, double dock_yaw, bool dock_backwards)
{
  const double yaw = dock_backwards ? dock_yaw + M_PI : dock_yaw;
  x += std::cos(yaw) * kServerBackwardProjection;
  y += std::sin(yaw) * kServerBackwardProjection;
}

}  // namespace tetra_docking

#endif  // TETRA_DOCKING__BACKWARD_PROJECTION_HPP_
