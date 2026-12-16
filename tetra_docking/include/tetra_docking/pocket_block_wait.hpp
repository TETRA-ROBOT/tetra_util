// 리프트 포트 다리 사이에서 옆·앞 여유가 모자랄 때 멈춰 기다릴지 판단 (ROS 없음, test/test_pocket_block_wait.cpp)
//
// 예전에는 스캔 한 장에서라도 외곽 가까이 점이 잡히면 바로 FailedToControl(905)로 도킹을 끝냈다. M 작업대 서버는
// 재시도가 없어(max_retries 0) 로봇이 다리 사이에 선 채 그대로 있었다 (실기 M 2026-12-16, 잠깐 잡힌 점 하나로 실패).
// 이제 막히면 서서 기다리고, 새 스캔이 clear_scans_to_resume 장 연달아 깨끗하면 이어서 들어간다. timeout 안에 안 풀리면 예전처럼 실패.
#pragma once

namespace tetra_docking
{

enum class PocketBlockDecision { kGo, kWait, kFail };

struct PocketBlockWait
{
  bool waiting{false};
  // 처음 막힌 시각 (s, 호출하는 쪽 기준)
  double since{0.0};
  // 막힌 뒤 연달아 깨끗했던 새 스캔 수. 한 장만 깨끗한 것은 같은 점이 깜빡이는 중일 수 있다
  int clear_scans{0};
};

// 새 스캔 한 장마다 부른다. timeout 이 0 이하면 기다리지 않고 바로 실패한다 (예전 동작)
inline PocketBlockDecision decidePocketBlock(
  PocketBlockWait & state, bool blocked, double now, double timeout, int clear_scans_to_resume)
{
  if (blocked) {
    if (!state.waiting) {
      state.waiting = true;
      state.since = now;
    }
    state.clear_scans = 0;
    return (timeout <= 0.0 || now - state.since > timeout) ? PocketBlockDecision::kFail : PocketBlockDecision::kWait;
  }
  if (!state.waiting) {
    return PocketBlockDecision::kGo;
  }
  if (++state.clear_scans >= clear_scans_to_resume) {
    state = PocketBlockWait{};
    return PocketBlockDecision::kGo;
  }
  return now - state.since > timeout ? PocketBlockDecision::kFail : PocketBlockDecision::kWait;
}

}  // namespace tetra_docking
