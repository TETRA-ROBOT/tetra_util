// 라이다 직선 도킹의 순수 계산 (line_dock.hpp 설명 참고)
#include "tetra_docking/line_dock.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "angles/angles.h"

namespace tetra_docking
{

namespace
{

struct FittedLine
{
  // 지나는 점(무게중심)과 단위 방향
  Point2 centroid;
  double dx{1.0};
  double dy{0.0};
  double rms{0.0};
};

// 전체 최소제곱(주성분) 직선. 끝점 두 개로 잇는 것보다 끝점 잡음에 덜 흔들린다
FittedLine fitLine(const std::vector<Point2> & points, std::size_t first, std::size_t last)
{
  FittedLine line;
  const double count = static_cast<double>(last - first + 1);
  for (std::size_t i = first; i <= last; ++i) {
    line.centroid.x += points[i].x / count;
    line.centroid.y += points[i].y / count;
  }
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (std::size_t i = first; i <= last; ++i) {
    const double ex = points[i].x - line.centroid.x;
    const double ey = points[i].y - line.centroid.y;
    sxx += ex * ex;
    syy += ey * ey;
    sxy += ex * ey;
  }
  const double angle = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  line.dx = std::cos(angle);
  line.dy = std::sin(angle);
  double sum = 0.0;
  for (std::size_t i = first; i <= last; ++i) {
    const double distance = -(points[i].x - line.centroid.x) * line.dy + (points[i].y - line.centroid.y) * line.dx;
    sum += distance * distance;
  }
  line.rms = std::sqrt(sum / count);
  return line;
}

double distanceToChord(const Point2 & point, const Point2 & a, const Point2 & b)
{
  const double length = std::hypot(b.x - a.x, b.y - a.y);
  if (length < 1e-9) {
    return std::hypot(point.x - a.x, point.y - a.y);
  }
  return std::abs((b.x - a.x) * (a.y - point.y) - (a.x - point.x) * (b.y - a.y)) / length;
}

// [first, last] 를 양 끝을 잇는 선에서 가장 먼 점이 split_distance 안이 될 때까지 나눈다
void splitRange(
  const std::vector<Point2> & points, std::size_t first, std::size_t last, const LineExtractionParams & params,
  std::vector<std::pair<std::size_t, std::size_t>> & ranges)
{
  if (last <= first) {
    return;
  }
  double worst = 0.0;
  std::size_t worst_index = first;
  for (std::size_t i = first + 1; i < last; ++i) {
    const double distance = distanceToChord(points[i], points[first], points[last]);
    if (distance > worst) {
      worst = distance;
      worst_index = i;
    }
  }
  if (worst > params.split_distance && worst_index > first && worst_index < last) {
    splitRange(points, first, worst_index, params, ranges);
    splitRange(points, worst_index, last, params, ranges);
    return;
  }
  ranges.emplace_back(first, last);
}

Point2 projectOnto(const FittedLine & line, const Point2 & point)
{
  const double t = (point.x - line.centroid.x) * line.dx + (point.y - line.centroid.y) * line.dy;
  return {line.centroid.x + t * line.dx, line.centroid.y + t * line.dy};
}

}  // namespace

double LineSegment::length() const
{
  return std::hypot(end.x - start.x, end.y - start.y);
}

std::vector<LineSegment> extractLineSegments(const std::vector<Point2> & points, const LineExtractionParams & params)
{
  std::vector<std::pair<std::size_t, std::size_t>> ranges;
  std::size_t cluster_start = 0;
  for (std::size_t i = 1; i <= points.size(); ++i) {
    const bool cluster_ends = i == points.size() ||
      std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y) > params.max_gap;
    if (cluster_ends) {
      if (i - cluster_start >= 2) {
        splitRange(points, cluster_start, i - 1, params, ranges);
      }
      cluster_start = i;
    }
  }
  std::vector<LineSegment> segments;
  const std::size_t min_points = std::max<std::size_t>(params.min_points, 2);
  for (const auto & [first, last] : ranges) {
    if (last - first + 1 < min_points) {
      continue;
    }
    const FittedLine line = fitLine(points, first, last);
    LineSegment segment;
    segment.start = projectOnto(line, points[first]);
    segment.end = projectOnto(line, points[last]);
    segment.points = last - first + 1;
    segment.rms = line.rms;
    const double length = segment.length();
    if (length < params.min_length || length > params.max_length || segment.rms > params.max_rms) {
      continue;
    }
    segments.push_back(segment);
  }
  return segments;
}

PlanarPose dockPoseFromLine(const LineSegment & segment, const Point2 & viewpoint, const LineDockOffset & offset)
{
  const Point2 middle{(segment.start.x + segment.end.x) / 2.0, (segment.start.y + segment.end.y) / 2.0};
  const double length = std::max(segment.length(), 1e-9);
  const double tx = (segment.end.x - segment.start.x) / length;
  const double ty = (segment.end.y - segment.start.y) / length;
  // 법선 두 방향 중 센서 쪽
  double nx = -ty;
  double ny = tx;
  if ((viewpoint.x - middle.x) * nx + (viewpoint.y - middle.y) * ny < 0.0) {
    nx = -nx;
    ny = -ny;
  }
  // 선분을 마주 보는 방향과 그때의 왼쪽
  const double facing_x = -nx;
  const double facing_y = -ny;
  const double left_x = -facing_y;
  const double left_y = facing_x;
  PlanarPose dock;
  dock.x = middle.x + offset.distance * nx + offset.lateral * left_x;
  dock.y = middle.y + offset.distance * ny + offset.lateral * left_y;
  const double heading = std::atan2(facing_y, facing_x) + (offset.backwards ? M_PI : 0.0);
  dock.yaw = angles::normalize_angle(heading + offset.yaw);
  return dock;
}

int closestLineDock(
  const std::vector<PlanarPose> & candidates, const PlanarPose & reference, double max_distance, double max_yaw)
{
  int best = -1;
  double best_distance = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < candidates.size(); ++i) {
    const double distance = std::hypot(candidates[i].x - reference.x, candidates[i].y - reference.y);
    const double yaw_error = std::abs(angles::normalize_angle(candidates[i].yaw - reference.yaw));
    if (distance > max_distance || yaw_error > max_yaw || distance >= best_distance) {
      continue;
    }
    best_distance = distance;
    best = static_cast<int>(i);
  }
  return best;
}

PlanarPose blendPose(const PlanarPose & previous, const PlanarPose & next, double coef)
{
  const double c = std::clamp(coef, 0.0, 1.0);
  PlanarPose blended;
  blended.x = previous.x + c * (next.x - previous.x);
  blended.y = previous.y + c * (next.y - previous.y);
  blended.yaw = angles::normalize_angle(previous.yaw + c * angles::normalize_angle(next.yaw - previous.yaw));
  return blended;
}

}  // namespace tetra_docking
