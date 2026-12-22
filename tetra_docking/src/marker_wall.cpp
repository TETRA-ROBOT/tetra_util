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

PocketCenter pocketCenter(const std::vector<LineSegment> & segments, const WallHeading & wall, const PocketCenterParams & params)
{
  PocketCenter best;
  if (!wall.found) {
    return best;
  }
  // 벽 법선을 +x 로 돌린 프레임으로 옮긴다
  const double c = std::cos(-wall.offset);
  const double s = std::sin(-wall.offset);
  auto rotate = [&](const Point2 & p) { return Point2{c * p.x - s * p.y, s * p.x + c * p.y}; };
  const double wall_x = rotate(wall.middle).x;
  struct Leg
  {
    double y;
    double length;
  };
  std::vector<Leg> left;
  std::vector<Leg> right;
  const double half = params.inner_width / 2.0;
  for (const auto & segment : segments) {
    const double length = segment.length();
    if (length < params.min_leg_length) {
      continue;
    }
    const Point2 a = rotate(segment.start);
    const Point2 b = rotate(segment.end);
    double angle = std::atan2(b.y - a.y, b.x - a.x);
    if (angle > M_PI / 2.0) {
      angle -= M_PI;
    } else if (angle < -M_PI / 2.0) {
      angle += M_PI;
    }
    const double middle_x = (a.x + b.x) / 2.0;
    const double y = (a.y + b.y) / 2.0;
    // 다리는 벽 앞(입구 쪽)에서 축과 나란하고, 안쪽 면이 등록 축에서 반폭 근처다
    if (std::abs(angle) > params.max_leg_angle || middle_x > wall_x + 0.05 || middle_x < wall_x - 2.5 ||
      std::abs(std::abs(y) - half) > params.max_center_offset + params.max_width_error)
    {
      continue;
    }
    (y > 0.0 ? left : right).push_back({y, length});
  }
  double best_score = -1.0;
  for (const auto & l : left) {
    for (const auto & r : right) {
      const double width = l.y - r.y;
      const double center = (l.y + r.y) / 2.0;
      if (std::abs(width - params.inner_width) > params.max_width_error || std::abs(center) > params.max_center_offset) {
        continue;
      }
      // 짧은 잡음 선분보다 길게 보인 다리 면을 고른다
      const double score = std::min(l.length, r.length);
      if (score > best_score) {
        best_score = score;
        best = {true, center, width, l.y, r.y};
      }
    }
  }
  return best;
}

}  // namespace tetra_docking
