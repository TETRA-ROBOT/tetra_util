#include "tetra_docking/marker_wall.hpp"

#include <cmath>

#include "angles/angles.h"

namespace tetra_docking
{

WallHeading wallHeading(const std::vector<LineSegment> & segments, const WallHeadingParams & params)
{
  WallHeading best;
  for (const auto & segment : segments) {
    const double length = segment.length();
    if (length < params.min_length || length <= best.length) {
      continue;
    }
    const Point2 middle{(segment.start.x + segment.end.x) / 2.0, (segment.start.y + segment.end.y) / 2.0};
    if (middle.x < params.min_ahead || middle.x > params.max_ahead || std::abs(middle.y) > params.max_lateral) {
      continue;
    }
    // 벽 방향에서 90 도 빼면 법선. 선분 방향(start→end)은 정해져 있지 않으므로 ±90 도 안으로 접는다
    double offset = angles::normalize_angle(std::atan2(segment.end.y - segment.start.y, segment.end.x - segment.start.x) - M_PI / 2.0);
    if (offset > M_PI / 2.0) {
      offset -= M_PI;
    } else if (offset < -M_PI / 2.0) {
      offset += M_PI;
    }
    if (std::abs(offset) > params.max_angle) {
      continue;
    }
    best = {true, offset, length, segment.rms, middle};
  }
  return best;
}

}  // namespace tetra_docking
