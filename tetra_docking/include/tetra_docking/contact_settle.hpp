// 충전 접점 뒤 범퍼 풀기 (순수 상태 기계, test/test_contact_settle.cpp). 플러그인 쪽은 src/contact_settle.cpp.
//
// 접점(docking_status)이 오면 contact_stop.cpp 가 바로 0 속도를 내지만, 바퀴가 1~2 cm 더 굴러 앞 범퍼가 눌린 채 서는 일이 있다.
// 그러면 웹에 범퍼 경고·LED 보라가 뜨고 휠 드라이버는 전진을 막는다. 그래서 접점이 붙은 뒤 범퍼가 눌려 있으면
// 범퍼가 풀릴 때까지 천천히 물러난다. 접점이 끊기면 멈추고 접점이 다시 올 때까지 조금 되돌아간다. 모든 단계에 거리·시간 상한이 있다.
// 도킹 서버는 waitForCharge 동안 속도를 내지 않고 isCharging 만 부르므로, 그 사이 플러그인이 몰아도 서버와 다투지 않는다.
#pragma once

namespace tetra_docking
{

struct ContactSettleParams
{
  double speed{0.02};            // 물러나기·되돌아가기 속도 (m/s). 0.02 보다 느리면 바퀴가 마찰을 못 이긴다 (관제 dock-speed.ts)
  double max_backoff{0.03};      // 이만큼 물러나도 범퍼가 안 풀리면 그만둔다 (m)
  double timeout{4.0};           // 전체 상한 (s). waitForCharge(wait_charge_timeout) 안에 끝나야 한다
  double stop_wait{0.3};         // 접점 뒤 바퀴가 서고 범퍼 값이 갱신될 때까지 기다린다 (s)
  double release_confirm{0.2};   // 범퍼가 이만큼 계속 풀려 있어야 끝낸다 (s)
  double contact_loss{0.1};      // 접점이 이만큼 계속 끊겨야 끊긴 것으로 본다 (s, docking_status 30 Hz 튐 거르기)
  double return_margin{0.005};   // 되돌아갈 때 처음 자리보다 이만큼 더 들어가면 그만둔다 (m)
};

enum class SettlePhase { kIdle, kStopping, kBackingOff, kConfirming, kReturning, kDone };

enum class SettleResult
{
  kNone,
  kNotPressed,       // 서 보니 범퍼가 안 눌려 있음 (움직이지 않음)
  kReleased,         // 물러나 범퍼가 풀렸고 접점은 그대로
  kContactRestored,  // 접점이 끊겨 되돌아갔고 접점이 다시 옴
  kMaxBackoff,       // max_backoff 만큼 물러나도 범퍼가 안 풀림
  kPressedAgain,     // 접점이 끊겼는데 범퍼가 눌려 있음 (접점·범퍼를 같이 만족할 자리가 없음, 휠 드라이버가 전진을 막아 되돌아갈 수 없다)
  kReturnLimit,      // 처음 자리를 지나도록 접점이 안 옴
  kNoBumperData,     // 범퍼 값이 끊김 (판단할 수 없어 움직이지 않음)
  kTimeout,
  kAborted,          // 호출부가 그만둠 (TF 실패, 도킹 서버가 부르지 않음)
};

struct ContactSettleInput
{
  double t{0.0};               // 시각 (s, 단조 증가)
  bool contact{false};         // 지금 docking_status 가 접점인가
  bool bumper_fresh{false};    // 범퍼 값이 끊기지 않았나
  bool bumper_pressed{false};  // 도킹 방향 범퍼가 눌렸나
  double travel{0.0};          // 시작 자리에서 도크 반대쪽으로 움직인 거리 (m, 도크 쪽이면 음수)
};

struct ContactSettleOutput
{
  double speed_away{0.0};  // 도크 반대쪽 + 속도 (m/s). 플러그인이 범퍼 방향 부호를 곱해 cmd_vel 로 낸다
  bool done{false};
  SettleResult result{SettleResult::kNone};
};

class ContactSettle
{
public:
  explicit ContactSettle(const ContactSettleParams & params = ContactSettleParams()) : params_(params) {}

  void setParams(const ContactSettleParams & params) { params_ = params; }
  const ContactSettleParams & params() const { return params_; }

  void start(double t);
  void abort();
  /** 진행 중인가 (시작했고 아직 안 끝남) */
  bool active() const { return phase_ != SettlePhase::kIdle && phase_ != SettlePhase::kDone; }
  SettlePhase phase() const { return phase_; }
  SettleResult result() const { return result_; }

  ContactSettleOutput step(const ContactSettleInput & in);

private:
  ContactSettleOutput finish(SettleResult result);
  ContactSettleOutput hold() const { return {0.0, false, SettleResult::kNone}; }
  ContactSettleOutput stepStopping(const ContactSettleInput & in, bool contact_lost);
  ContactSettleOutput stepBackingOff(const ContactSettleInput & in, bool contact_lost);
  ContactSettleOutput stepConfirming(const ContactSettleInput & in, bool contact_lost);
  ContactSettleOutput stepReturning(const ContactSettleInput & in);

  ContactSettleParams params_;
  SettlePhase phase_{SettlePhase::kIdle};
  SettleResult result_{SettleResult::kNone};
  double started_{0.0};
  double confirm_started_{0.0};
  double contact_lost_since_{-1.0};
};

/** 로그용 이름 */
const char * settleResultName(SettleResult result);

}  // namespace tetra_docking
