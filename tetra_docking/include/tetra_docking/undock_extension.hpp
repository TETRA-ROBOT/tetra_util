// 언도킹 거리 늘리기 (순수 계산, test/test_undock_extension.cpp).
//
// 도킹 서버의 UndockRobot 은 지금 자리에서 staging_x_offset(모델 YAML)만큼만 물러난다. 관제가 지도에 그리는 도킹 준비 지점
// (docking_distance)은 그보다 멀어, 나머지를 관제가 Nav2 BackUp 으로 마저 몰았다. 그런데 옆에 벽이 있으면 collision_monitor 가
// BackUp 을 세워 준비 지점 앞 0.09~0.14 m 에서 멈췄고(실기 H 2026-12-22 15:50, 16:49, 17:03), EDU 는 BackUp 이 없어 늘 모자랐다.
// 관제가 목표 직전에 남은 거리(<dock>.undock_staging_distance)를 넣으면 UndockRobot 한 번으로 준비 지점까지 나온다.
#ifndef TETRA_DOCKING__UNDOCK_EXTENSION_HPP_
#define TETRA_DOCKING__UNDOCK_EXTENSION_HPP_

#include <algorithm>
#include <cmath>

namespace tetra_docking
{

// 관제 dock-exit.ts MAX_DISTANCE_M 과 같다. 이보다 멀면 도크 자리를 잘못 안 것이다
constexpr double kMaxUndockStagingDistance = 2.0;
// 언도킹은 로봇 자신의 자세를 도크 자세로 넘긴다 (docking_server undockRobot)
constexpr double kUndockPoseTolerance = 0.02;

/** @returns 파라미터로 받을 수 있는 값이면 true (0 은 YAML 거리 그대로) */
inline bool validUndockStagingDistance(double distance)
{
  return std::isfinite(distance) && distance >= 0.0 && distance <= kMaxUndockStagingDistance;
}

/**
 * 언도킹 staging 을 로봇 자리에서 requested 만큼 떨어진 곳까지 도크 축을 따라 민다.
 * YAML 거리보다 짧아지지는 않는다 (M 은 다리를 벗어나는 데 그 거리가 필요하다).
 * @param staging_x,staging_y YAML 거리로 구한 staging. 늘린 자리로 바꾼다
 * @param origin_x,origin_y staging 을 구한 도크 자세 (로봇 자세, 또는 고정한 작업대 자세)
 * @param requested 로봇이 물러날 거리 (m, 0 이하면 그대로)
 * @returns 늘렸으면 true
 */
inline bool extendUndockStaging(
  double & staging_x, double & staging_y, double origin_x, double origin_y,
  double robot_x, double robot_y, double requested)
{
  const double yaml_distance = std::hypot(staging_x - origin_x, staging_y - origin_y);
  if (!(requested > 0.0) || !validUndockStagingDistance(requested) || yaml_distance < 1e-3) {
    return false;
  }
  // 방향은 YAML staging 이 정한다: 앞 도킹은 뒤로, 후진 도킹(M)은 앞으로
  const double ux = (staging_x - origin_x) / yaml_distance;
  const double uy = (staging_y - origin_y) / yaml_distance;
  const double already_out = (robot_x - origin_x) * ux + (robot_y - origin_y) * uy;
  const double distance = already_out + requested;
  if (distance <= yaml_distance) {
    return false;
  }
  staging_x = origin_x + ux * distance;
  staging_y = origin_y + uy * distance;
  return true;
}

}  // namespace tetra_docking

#endif  // TETRA_DOCKING__UNDOCK_EXTENSION_HPP_
