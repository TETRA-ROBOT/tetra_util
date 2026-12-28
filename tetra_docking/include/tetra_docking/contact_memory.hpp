// 첫 접점 자리의 기억이 지난 도킹 것인지 (순수 계산, test/test_contact_memory.cpp). 쓰는 쪽은 src/contact_reseat.cpp.
//
// 접점 기억은 접근(getRefinedPose 시각)으로 구분하는데, 새 도킹의 시작 때 도킹 서버가 이미 붙어 있는지 보려고 isCharging 을 한 번 부른다.
// 그때는 아직 새 접근이 없어 지난 접근의 기억이 그대로 맞아 보였고, 충전기 앞에서 다시 앉히기 명령이 한 번 나갔다
// (실기 M 2026-12-28 14:25·14:27·14:28, 0.015 m/s). 도킹 중에는 isCharging 이 이어서 불리므로 오래 안 불렸으면 지난 도킹이다.
#pragma once

#include <algorithm>
#include <cstdint>

namespace tetra_docking
{

class ContactMemory
{
public:
  // 접점 뒤 접점 기다림으로 넘어가는 틈보다 넉넉하고, 도킹과 다음 도킹 사이보다 짧다
  static constexpr int64_t kStaleNs = 1000000000;

  /** 첫 접점 자리를 기억했다 */
  void note(int64_t now_ns) { last_ns_ = now_ns; }

  /**
   * isCharging 마다 한 번
   * @returns 기억이 지난 도킹 것이라 지워야 하면 true
   */
  bool isStale(int64_t now_ns)
  {
    const bool stale = last_ns_ != 0 && now_ns - last_ns_ > kStaleNs;
    last_ns_ = std::max(last_ns_, now_ns);
    return stale;
  }

private:
  int64_t last_ns_{0};
};

}  // namespace tetra_docking
