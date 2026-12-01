// 도킹할 AprilTag 고르기 (tag_select.hpp 설명 참고)
#include "tetra_docking/tag_select.hpp"

#include <cmath>
#include <limits>

namespace tetra_docking
{

void RecentTagIds::record(const std::vector<int> & ids, int64_t now_ns)
{
  std::lock_guard<std::mutex> lock(mutex_);
  for (const int id : ids) {
    last_seen_ns_[id] = now_ns;
  }
}

std::vector<int> RecentTagIds::seenSince(int64_t oldest_ns) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<int> ids;
  for (const auto & [id, seen_ns] : last_seen_ns_) {
    if (seen_ns >= oldest_ns) {
      ids.push_back(id);
    }
  }
  return ids;
}

int closestDockTag(const std::vector<TagDockCandidate> & candidates, double ref_x, double ref_y)
{
  int best = -1;
  double best_distance = std::numeric_limits<double>::infinity();
  for (const auto & candidate : candidates) {
    const double distance = std::hypot(candidate.x - ref_x, candidate.y - ref_y);
    if (distance < best_distance) {
      best_distance = distance;
      best = candidate.id;
    }
  }
  return best;
}

}  // namespace tetra_docking
