// 충전 접점 뒤 범퍼 풀기 상태 기계 (순수, include/tetra_docking/contact_settle.hpp 설명)
#include "tetra_docking/contact_settle.hpp"

namespace tetra_docking
{

void ContactSettle::start(double t)
{
  phase_ = SettlePhase::kStopping;
  result_ = SettleResult::kNone;
  started_ = t;
  confirm_started_ = t;
  contact_lost_since_ = -1.0;
}

void ContactSettle::abort()
{
  if (active()) {
    finish(SettleResult::kAborted);
  }
}

ContactSettleOutput ContactSettle::finish(SettleResult result)
{
  phase_ = SettlePhase::kDone;
  result_ = result;
  return {0.0, true, result};
}

ContactSettleOutput ContactSettle::step(const ContactSettleInput & in)
{
  if (!active()) {
    return {0.0, phase_ == SettlePhase::kDone, result_};
  }
  if (in.t - started_ > params_.timeout) {
    return finish(SettleResult::kTimeout);
  }
  if (in.contact) {
    contact_lost_since_ = -1.0;
  } else if (contact_lost_since_ < 0.0) {
    contact_lost_since_ = in.t;
  }
  const bool contact_lost = !in.contact && in.t - contact_lost_since_ >= params_.contact_loss;
  switch (phase_) {
    case SettlePhase::kStopping:
      return stepStopping(in, contact_lost);
    case SettlePhase::kBackingOff:
      return stepBackingOff(in, contact_lost);
    case SettlePhase::kConfirming:
      return stepConfirming(in, contact_lost);
    case SettlePhase::kReturning:
      return stepReturning(in);
    default:
      return finish(SettleResult::kAborted);
  }
}

// 바퀴가 다 서고 범퍼 값이 최신이 될 때까지 0 을 낸다. 그 뒤 범퍼가 안 눌려 있으면 움직이지 않고 끝낸다
ContactSettleOutput ContactSettle::stepStopping(const ContactSettleInput & in, bool contact_lost)
{
  if (in.t - started_ < params_.stop_wait) {
    return hold();
  }
  if (!in.bumper_fresh) {
    return finish(SettleResult::kNoBumperData);
  }
  if (!in.bumper_pressed) {
    return finish(SettleResult::kNotPressed);
  }
  phase_ = SettlePhase::kBackingOff;
  return stepBackingOff(in, contact_lost);
}

ContactSettleOutput ContactSettle::stepBackingOff(const ContactSettleInput & in, bool contact_lost)
{
  if (contact_lost) {
    // 물러나다 접점이 끊겼다: 이번 주기는 서고, 다음 주기부터 도크 쪽으로 되돌아간다
    phase_ = SettlePhase::kReturning;
    return hold();
  }
  if (!in.bumper_fresh) {
    return finish(SettleResult::kNoBumperData);
  }
  if (!in.bumper_pressed) {
    phase_ = SettlePhase::kConfirming;
    confirm_started_ = in.t;
    return hold();
  }
  if (in.travel >= params_.max_backoff) {
    return finish(SettleResult::kMaxBackoff);
  }
  return {params_.speed, false, SettleResult::kNone};
}

ContactSettleOutput ContactSettle::stepConfirming(const ContactSettleInput & in, bool contact_lost)
{
  if (contact_lost) {
    phase_ = SettlePhase::kReturning;
    return hold();
  }
  if (!in.bumper_fresh) {
    return finish(SettleResult::kNoBumperData);
  }
  if (in.bumper_pressed) {
    // 서는 사이 다시 눌렸다 (범퍼 스위치 경계). 거리 상한 안에서 마저 물러난다
    phase_ = SettlePhase::kBackingOff;
    return hold();
  }
  if (in.t - confirm_started_ >= params_.release_confirm) {
    return finish(SettleResult::kReleased);
  }
  return hold();
}

// 접점을 다시 찾을 때까지 도크 쪽으로 천천히 간다. 범퍼가 다시 눌리거나 처음 자리를 지나면 그만둔다
ContactSettleOutput ContactSettle::stepReturning(const ContactSettleInput & in)
{
  if (in.contact) {
    return finish(SettleResult::kContactRestored);
  }
  if (in.bumper_fresh && in.bumper_pressed) {
    return finish(SettleResult::kPressedAgain);
  }
  if (in.travel <= -params_.return_margin) {
    return finish(SettleResult::kReturnLimit);
  }
  return {-params_.speed, false, SettleResult::kNone};
}

const char * settleResultName(SettleResult result)
{
  switch (result) {
    case SettleResult::kNotPressed: return "bumper not pressed";
    case SettleResult::kReleased: return "bumper released, contact kept";
    case SettleResult::kContactRestored: return "contact restored after moving back in";
    case SettleResult::kMaxBackoff: return "bumper still pressed at the back-off limit";
    case SettleResult::kPressedAgain: return "contact lost while the bumper is pressed";
    case SettleResult::kReturnLimit: return "contact did not return at the starting point";
    case SettleResult::kNoBumperData: return "no fresh bumper data";
    case SettleResult::kTimeout: return "timed out";
    case SettleResult::kAborted: return "aborted";
    default: return "none";
  }
}

}  // namespace tetra_docking
