#include "tetra_grid_mapper/pose_jump.hpp"

#include <algorithm>
#include <cmath>

namespace tetra_grid_mapper
{

bool isPoseJump(const Pose2 & previous, const Pose2 & current, double dt, const PoseJumpLimits & limits)
{
  const double elapsed = std::max(0.0, std::isfinite(dt) ? dt : 0.0);
  const double moved = std::hypot(current.x - previous.x, current.y - previous.y);
  const double turned = std::abs(std::remainder(current.yaw - previous.yaw, 2.0 * M_PI));
  // NaN 자세도 튄 것으로 본다 (비교가 거짓이 되지 않게 부정형으로 쓴다)
  const bool moved_ok = moved <= limits.max_jump + limits.max_speed * elapsed;
  const bool turned_ok = turned <= limits.max_yaw_jump + limits.max_yaw_rate * elapsed;
  return !(moved_ok && turned_ok);
}

}  // namespace tetra_grid_mapper
