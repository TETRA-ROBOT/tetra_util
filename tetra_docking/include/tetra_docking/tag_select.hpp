#pragma once

// 도킹할 AprilTag 고르기. ROS 없이 테스트한다 (test/test_tag_select.cpp)
//
// 예전에는 dock id 를 모르는 곳(staging 추정, 멈춰서 확인, yaw 고정, 언도킹 판단)에서 마지막 검출 메시지의 첫 태그를 썼다.
// 충전기 두 대가 나란히 있거나 다른 AprilTag 가 같이 보이면 staging 축이 다른 태그에서 나왔다.
// 이제 도킹 목표에 마커 번호(dock id)가 있으면 그 태그만 쓰고, 없으면(getStagingPose 는 id 를 받지 않는다, 검출 목표는 id 가 비었다)
// 목표 도크 자세에 가장 가까운 태그를 골라 그 도킹 동안 계속 쓴다.

#include <cstdint>
#include <map>
#include <mutex>
#include <vector>

namespace tetra_docking
{

/** 최근 검출된 태그 번호와 본 시각. 구독 스레드가 쓰고 도킹 액션 스레드가 읽는다 */
class RecentTagIds
{
public:
  void record(const std::vector<int> & ids, int64_t now_ns);
  /** oldest_ns 이후에 본 번호 (작은 번호부터) */
  std::vector<int> seenSince(int64_t oldest_ns) const;

private:
  mutable std::mutex mutex_;
  std::map<int, int64_t> last_seen_ns_;
};

/** 태그 하나로 구한 도크 위치 (기준 자세와 같은 프레임) */
struct TagDockCandidate
{
  int id{-1};
  double x{0.0};
  double y{0.0};
};

/**
 * 기준 도크 위치에 가장 가까운 후보의 번호. 등록 위치가 AMCL 오차만큼 틀려도 옆 충전기(보통 1 m 안팎 떨어짐)보다는 가깝다
 * @return 후보가 없으면 -1
 */
int closestDockTag(const std::vector<TagDockCandidate> & candidates, double ref_x, double ref_y);

}  // namespace tetra_docking
