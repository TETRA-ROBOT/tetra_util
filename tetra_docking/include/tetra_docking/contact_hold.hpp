// 충전 접점 유지 확인 (순수 계산, test/test_contact_hold.cpp). 플러그인 쪽은 src/contact_hold.cpp.
//
// 예전에는 접점이 한 번만 잡혀도 waitForCharge 가 끝나 도킹 성공이 됐다. 접점 가장자리에 걸쳐 선 로봇은 곧 접점이 떨어지는데,
// 그때는 도킹 목표가 이미 끝나 다시 앉히기(contact_reseat)·재시도(max_retries)가 돌지 못했다
// (실기 M 2026-12-28 12:13: 성공 약 2 초 뒤 접점이 끊겨 약 9 분 30 초 동안 충전하지 않았다).
// 접점이 이어진 시간을 재고, 정한 시간만큼 이어져야 충전으로 본다. 그 사이 끊기면 아직 도킹 중이라 다시 앉히기와 재시도가 그대로 돈다.
#pragma once

namespace tetra_docking
{

struct ContactHoldParams
{
  double hold{0.0};          // 접점이 이만큼 이어져야 충전으로 본다 (s). 0 이면 예전처럼 바로
  double contact_loss{0.1};  // 이보다 짧게 끊긴 것은 신호 튐으로 보고 이어 센다 (s, contact_settle 과 같은 값)
  double abandon{0.2};       // 이보다 오래 안 불렸으면 다른 도킹이다. 처음부터 센다 (s, contact_settle 과 같은 값)
};

class ContactHold
{
public:
  explicit ContactHold(const ContactHoldParams & params = ContactHoldParams()) : params_(params) {}

  void setParams(const ContactHoldParams & params)
  {
    params_ = params;
    reset();
  }
  const ContactHoldParams & params() const { return params_; }

  void reset()
  {
    since_ = -1.0;
    last_contact_ = -1.0;
    last_step_ = -1.0;
  }

  /**
   * isCharging 마다 한 번
   * @param t 시각 (s, 단조 증가)
   * @param contact 지금 접점이 잡혀 있나
   * @returns 접점이 hold 동안 이어졌고 지금도 잡혀 있으면 true
   */
  bool step(double t, bool contact)
  {
    dropped_after_ = -1.0;
    if (last_step_ >= 0.0 && t - last_step_ > params_.abandon) {
      reset();
    }
    last_step_ = t;
    if (contact) {
      if (since_ < 0.0) {
        since_ = t;
      }
      last_contact_ = t;
      return t - since_ >= params_.hold;
    }
    if (since_ >= 0.0 && t - last_contact_ > params_.contact_loss) {
      dropped_after_ = held();
      since_ = -1.0;
    }
    return false;
  }

  /** 접점을 세는 중인가 */
  bool counting() const { return since_ >= 0.0; }
  /** 지금까지 이어진 시간 (s) */
  double held() const { return since_ < 0.0 ? 0.0 : last_contact_ - since_; }
  /** 방금 step 에서 접점이 끊겼으면 그때까지 이어진 시간 (s), 아니면 음수. 지난 도킹의 기억을 지운 것은 끊김이 아니다 */
  double droppedAfter() const { return dropped_after_; }

private:
  ContactHoldParams params_;
  double since_{-1.0};
  double last_contact_{-1.0};
  double last_step_{-1.0};
  double dropped_after_{-1.0};
};

/**
 * 도킹 서버는 wait_charge_timeout 이 지나면 접점이 있어도 실패(906)로 끝낸다. 유지 시간이 그보다 길면 도킹이 늘 실패하므로 줄인다
 * @param hold 설정한 유지 시간 (s)
 * @param wait_charge_timeout 도킹 서버 값 (s). 모르면 0 이하
 */
inline double fitHoldToTimeout(double hold, double wait_charge_timeout)
{
  constexpr double kMargin = 1.0;
  if (hold <= 0.0) {
    return 0.0;
  }
  if (wait_charge_timeout <= 0.0) {
    return hold;
  }
  const double limit = wait_charge_timeout - kMargin;
  return limit <= 0.0 ? 0.0 : (hold < limit ? hold : limit);
}

}  // namespace tetra_docking
