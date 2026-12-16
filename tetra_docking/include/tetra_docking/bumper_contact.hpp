// 범퍼 접촉 도킹의 순수 판단 (ROS 없음, test/test_bumper_contact.cpp).
// 충전 신호(docking_status)가 없는 도크(작업대, 신호선이 끊긴 충전기)는 도킹 방향 범퍼가 눌리는 것을 도착으로 본다.
// 예전에는 이런 도크도 자세(docking_threshold)로만 도착을 봐, 등록 자세가 몇 cm 틀리면 도크 앞에 서거나 계속 밀었다.
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

namespace tetra_docking
{

/** 도크 축 기준 로봇 위치. depth 는 도크 쪽(도크 yaw 방향) +, 0 이면 도크 자세 깊이. lateral 은 도크 축 왼쪽 + */
struct DockAxisOffset
{
  double depth{0.0};
  double lateral{0.0};
};

/**
 * @param robot_x,robot_y 로봇 위치 (도크 자세와 같은 프레임)
 * @param dock_x,dock_y,dock_yaw 도크 자세. 도킹 서버는 제어 목표를 이 yaw 방향(도크 안쪽)으로 민다
 */
inline DockAxisOffset robotInDockAxis(double robot_x, double robot_y, double dock_x, double dock_y, double dock_yaw)
{
  const double dx = robot_x - dock_x;
  const double dy = robot_y - dock_y;
  return {std::cos(dock_yaw) * dx + std::sin(dock_yaw) * dy, -std::sin(dock_yaw) * dx + std::cos(dock_yaw) * dy};
}

struct BumperContactParams
{
  // 도크 자세보다 이만큼 앞(m)부터 눌림을 도착으로 본다. 그보다 앞에서 눌리면 도크가 아니라 다른 것에 닿은 것이다
  double window{0.15};
  // 도크 자세를 이만큼(m) 지나도 눌리지 않으면 멈춘다 (끝없이 밀지 않게). 도킹 서버는 목표를 0.25 m 더 안쪽에 둬 계속 민다
  double overtravel{0.05};
  // 이만큼(s) 계속 눌려야 도착으로 본다 (bumper_data 30 Hz, 튐 거르기)
  double hold{0.1};
  // 도크 축에서 이보다 옆이면(m) 이 도크의 판단을 하지 않는다 (지난 도킹의 기준 자세가 남아 있을 때)
  double lateral_window{0.3};
};

enum class BumperContactDecision
{
  kKeepApproaching,  // 아직 안 눌림
  kDocked,           // 도크 앞 범위에서 눌림 = 도착
  kPressedEarly,     // 도크 앞 범위 밖에서 눌림 = 다른 것에 닿음
  kOvershot,         // 도크 자세를 overtravel 넘게 지났는데 안 눌림
};

/**
 * @param axis 도크 축 기준 로봇 위치
 * @param pressed_for 범퍼가 계속 눌린 시간 (s). 안 눌렸거나 범퍼 값이 끊겼으면 음수
 * @param approaching 지금 도킹 접근 중인가. 목표 시작의 "이미 도킹됨" 확인에서는 지나침으로 멈추지 않는다
 * @param tapped 방금(BumperMonitor::kTapWindowNs 안) hold 보다 짧게 눌렸다 풀렸나. 도크 앞 범위에서면 도착이다:
 *   휠 드라이버(bumper_stop)는 한 번 눌리면 0·후진 명령을 받을 때까지 전진을 막아, 도크에 닿고 튕겨 풀린 범퍼는
 *   다시 눌리지 않는다 (실기 M 2026-12-16: 작업대 끝에서 잠깐 눌린 뒤 40 초 서 있다 시간 초과).
 *   범위 밖의 짧은 눌림은 예전처럼 무시한다 (튐으로 도킹을 멈추지 않게)
 */
inline BumperContactDecision decideBumperContact(
  const DockAxisOffset & axis, double pressed_for, bool approaching, const BumperContactParams & params,
  bool tapped = false)
{
  const bool beside_dock = std::abs(axis.lateral) <= params.lateral_window;
  if (tapped && beside_dock && axis.depth >= -params.window) {
    return BumperContactDecision::kDocked;
  }
  if (pressed_for >= params.hold) {
    return beside_dock && axis.depth >= -params.window ?
           BumperContactDecision::kDocked : BumperContactDecision::kPressedEarly;
  }
  if (approaching && beside_dock && axis.depth > params.overtravel) {
    return BumperContactDecision::kOvershot;
  }
  return BumperContactDecision::kKeepApproaching;
}

/**
 * @param bumper_mask 도킹 방향 범퍼 비트 (tetra_wheel_driver bumper_data: 0x01 앞, 0x08 뒤)
 * @returns 그 범퍼에서 물러나는 방향의 base_link x 부호 (앞 범퍼면 -1 후진, 뒤 범퍼면 +1). 모르는 비트면 0
 */
inline double awayFromBumperSign(int bumper_mask)
{
  if ((bumper_mask & 0x01) != 0) {
    return -1.0;
  }
  if ((bumper_mask & 0x08) != 0) {
    return 1.0;
  }
  return 0.0;
}

/**
 * 범퍼 토픽 값을 받아 "몇 초째 눌렸나"를 답한다. 구독 콜백 스레드와 도킹 액션 스레드가 같이 쓰므로 원자 값만 둔다.
 * 구동 드라이버가 멈춰 마지막 "눌림"만 남은 경우는 믿지 않는다 (bumper_guard.cpp 와 같은 0.5 s)
 */
class BumperMonitor
{
public:
  static constexpr int64_t kStaleNs = 500000000;
  // 눌렸다 풀린 것을 이만큼 동안 "방금 닿음"으로 기억한다 (도킹 서버가 50 Hz 로 묻는다)
  static constexpr int64_t kTapWindowNs = 500000000;

  void setMask(int mask) { mask_ = mask; }
  int mask() const { return mask_; }

  void update(int data, int64_t now_ns)
  {
    last_msg_ns_ = now_ns;
    last_data_ = data;
    if ((data & mask_.load()) == 0) {
      if (pressed_since_ns_.load() != 0) {
        released_ns_ = now_ns;
      }
      pressed_since_ns_ = 0;
    } else if (pressed_since_ns_.load() == 0) {
      pressed_since_ns_ = now_ns;
    }
  }

  bool fresh(int64_t now_ns) const
  {
    const int64_t last = last_msg_ns_.load();
    return last != 0 && now_ns - last <= kStaleNs;
  }

  bool pressed(int64_t now_ns) const
  {
    return fresh(now_ns) && (last_data_.load() & mask_.load()) != 0;
  }

  /** @returns 계속 눌린 시간 (s). 안 눌렸거나 끊겼으면 -1 */
  double pressedFor(int64_t now_ns) const
  {
    const int64_t since = pressed_since_ns_.load();
    if (since == 0 || !fresh(now_ns)) {
      return -1.0;
    }
    return static_cast<double>(now_ns - since) / 1e9;
  }

  /** @returns 눌렸다 풀린 지 kTapWindowNs 안이면 true (지금 눌려 있으면 pressedFor 가 답한다) */
  bool tapped(int64_t now_ns) const
  {
    const int64_t released = released_ns_.load();
    return released != 0 && fresh(now_ns) && now_ns - released <= kTapWindowNs;
  }

private:
  std::atomic<int> mask_{0x01};
  std::atomic<int> last_data_{0};
  std::atomic<int64_t> last_msg_ns_{0};
  std::atomic<int64_t> pressed_since_ns_{0};
  std::atomic<int64_t> released_ns_{0};
};

}  // namespace tetra_docking
