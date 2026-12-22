#pragma once

// 작업대 카메라 마커 도킹의 입구 앞 정렬에 쓰는 계산 (ROS 없이 테스트한다: test/test_marker_dock_average.cpp). 로봇을 모는 쪽은 src/lift_marker_align.cpp
//
// 20 cm AR 마커를 2 m 에서 보면 방향이 한 장마다 7~9 도씩 흔들렸다 (실기 H 2026-12-22: -41.9, -34.7, -35.7, -33.0 도).
// 도크 자리는 마커 면에서 0.62 m 앞이라 방향 오차가 접근 지점에서 옆 15~25 cm 가 되고, 양옆 여유 6.6 cm 인 다리 사이로
// graceful 제어기가 28 도까지 꺾어 들어가다 다리 끝에 부딪쳤다. 그래서
//   - 서서 여러 장을 모아 위치를 평균하고 (MarkerDockAverage),
//   - 방향은 지도에 등록한 작업대 방향을 쓸 수 있게 한다 (dockFromMarker 에 등록 방향을 넣는다).

#include <algorithm>
#include <cmath>
#include <vector>

#include "tetra_docking/pocket_detection.hpp"

namespace tetra_docking
{

/**
 * 마커 자리(고정 프레임)와 방향에서 도크 자세: 방향으로 이동량(translation, 마커 면 → 도킹을 마친 base)을 더한다
 * @param marker_x 마커 자리 x (m)
 * @param marker_y 마커 자리 y (m)
 * @param yaw 도크 방향 (rad, 마커에서 잰 값이나 등록 방향)
 */
inline PocketPose dockFromMarker(double marker_x, double marker_y, double yaw, double translation_x, double translation_y)
{
  return {
    marker_x + std::cos(yaw) * translation_x - std::sin(yaw) * translation_y,
    marker_y + std::sin(yaw) * translation_x + std::cos(yaw) * translation_y,
    yaw};
}

/** 서서 모은 도크 자세들의 평균. 방향은 원형 평균이다 */
class MarkerDockAverage
{
public:
  /// 이보다 많이 모이면 오래된 것부터 버린다
  static constexpr std::size_t kMaxSamples = 60;

  void reset() { samples_.clear(); }

  void add(const PocketPose & dock)
  {
    if (samples_.size() >= kMaxSamples) {
      samples_.erase(samples_.begin());
    }
    samples_.push_back(dock);
  }

  std::size_t count() const { return samples_.size(); }

  /** @returns 평균 자세. 모은 것이 없으면 0 자세 (count 를 먼저 본다) */
  PocketPose mean() const
  {
    PocketPose out;
    if (samples_.empty()) {
      return out;
    }
    double sum_cos = 0.0;
    double sum_sin = 0.0;
    for (const auto & s : samples_) {
      out.x += s.x;
      out.y += s.y;
      sum_cos += std::cos(s.yaw);
      sum_sin += std::sin(s.yaw);
    }
    const double n = static_cast<double>(samples_.size());
    out.x /= n;
    out.y /= n;
    out.yaw = std::atan2(sum_sin, sum_cos);
    return out;
  }

  /** @returns 평균에서 가장 멀리 벗어난 방향 (rad). 마커 방향이 얼마나 흔들렸는지 로그로 남긴다 */
  double yawSpread() const
  {
    const double center = mean().yaw;
    double spread = 0.0;
    for (const auto & s : samples_) {
      spread = std::max(spread, std::abs(std::remainder(s.yaw - center, 2.0 * M_PI)));
    }
    return spread;
  }

  /** @returns 평균에서 가장 멀리 벗어난 자리 (m) */
  double positionSpread() const
  {
    const PocketPose center = mean();
    double spread = 0.0;
    for (const auto & s : samples_) {
      spread = std::max(spread, std::hypot(s.x - center.x, s.y - center.y));
    }
    return spread;
  }

private:
  std::vector<PocketPose> samples_;
};

}  // namespace tetra_docking
