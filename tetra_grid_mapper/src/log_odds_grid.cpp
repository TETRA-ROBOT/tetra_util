#include "tetra_grid_mapper/log_odds_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace tetra_grid_mapper
{

LogOddsGrid::LogOddsGrid(const GridParams & params)
: params_(params) {}

int LogOddsGrid::cellX(double x) const
{
  return static_cast<int>(std::floor((x - origin_x_) / params_.resolution));
}

int LogOddsGrid::cellY(double y) const
{
  return static_cast<int>(std::floor((y - origin_y_) / params_.resolution));
}

bool LogOddsGrid::canContain(double min_x, double min_y, double max_x, double max_y) const
{
  if (!std::isfinite(min_x) || !std::isfinite(min_y) || !std::isfinite(max_x) || !std::isfinite(max_y)) {
    return false;
  }
  if (!empty()) {
    const double res = params_.resolution;
    min_x = std::min(min_x, origin_x_);
    min_y = std::min(min_y, origin_y_);
    max_x = std::max(max_x, origin_x_ + width_ * res);
    max_y = std::max(max_y, origin_y_ + height_ * res);
  }
  // 칸 경계 맞춤으로 한 칸쯤 더 커질 수 있다
  const double limit = params_.max_extent - 2.0 * params_.resolution;
  return max_x - min_x <= limit && max_y - min_y <= limit;
}

namespace
{
// 담아야 할 길이 needed 에 양쪽 여백을 붙이되 한 변이 max_extent 를 넘지 않게 줄인다
double clippedMargin(double margin, double needed, double max_extent)
{
  return std::clamp((max_extent - needed) / 2.0, 0.0, margin);
}
}  // namespace

bool LogOddsGrid::ensureContains(double min_x, double min_y, double max_x, double max_y)
{
  const double res = params_.resolution;
  if (!empty() && min_x >= origin_x_ && min_y >= origin_y_ &&
    max_x < origin_x_ + width_ * res && max_y < origin_y_ + height_ * res)
  {
    return true;
  }
  if (!canContain(min_x, min_y, max_x, max_y)) {
    return false;
  }
  if (!empty()) {
    min_x = std::min(min_x, origin_x_);
    min_y = std::min(min_y, origin_y_);
    max_x = std::max(max_x, origin_x_ + width_ * res);
    max_y = std::max(max_y, origin_y_ + height_ * res);
  }
  const double limit = params_.max_extent - 2.0 * res;
  const double margin_x = clippedMargin(params_.grow_margin, max_x - min_x, limit);
  const double margin_y = clippedMargin(params_.grow_margin, max_y - min_y, limit);
  // 칸 경계에 맞춰 원점을 옮겨야 예전 칸이 정수 칸만큼만 밀린다
  double new_min_x = min_x - margin_x;
  double new_min_y = min_y - margin_y;
  double new_max_x = max_x + margin_x;
  double new_max_y = max_y + margin_y;
  if (!empty()) {
    new_min_x = std::min(new_min_x, origin_x_);
    new_min_y = std::min(new_min_y, origin_y_);
    new_max_x = std::max(new_max_x, origin_x_ + width_ * res);
    new_max_y = std::max(new_max_y, origin_y_ + height_ * res);
    new_min_x = origin_x_ - std::ceil((origin_x_ - new_min_x) / res) * res;
    new_min_y = origin_y_ - std::ceil((origin_y_ - new_min_y) / res) * res;
  }
  const int new_width = static_cast<int>(std::ceil((new_max_x - new_min_x) / res));
  const int new_height = static_cast<int>(std::ceil((new_max_y - new_min_y) / res));
  std::vector<float> new_log_odds(static_cast<size_t>(new_width) * new_height, 0.0f);
  std::vector<uint8_t> new_observed(static_cast<size_t>(new_width) * new_height, 0);
  const int shift_x = empty() ? 0 : static_cast<int>(std::lround((origin_x_ - new_min_x) / res));
  const int shift_y = empty() ? 0 : static_cast<int>(std::lround((origin_y_ - new_min_y) / res));
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const size_t from = static_cast<size_t>(y) * width_ + x;
      const size_t to = static_cast<size_t>(y + shift_y) * new_width + (x + shift_x);
      new_log_odds[to] = log_odds_[from];
      new_observed[to] = observed_[from];
    }
  }
  origin_x_ = new_min_x;
  origin_y_ = new_min_y;
  width_ = new_width;
  height_ = new_height;
  log_odds_.swap(new_log_odds);
  observed_.swap(new_observed);
  return true;
}

void LogOddsGrid::update(int cx, int cy, float delta)
{
  if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {return;}
  const size_t index = static_cast<size_t>(cy) * width_ + cx;
  log_odds_[index] = std::clamp(log_odds_[index] + delta, params_.min_log_odds, params_.max_log_odds);
  observed_[index] = 1;
}

bool LogOddsGrid::insertRay(double ox, double oy, double ex, double ey, bool hit)
{
  // 지도 안에 담긴 좌표만 칸 번호(int)로 바꾼다. 멀리 튄 좌표를 그대로 바꾸면 int 를 넘친다.
  // NaN 은 먼저 본다: std::min(0, NaN) 은 0 이라 감싸는 사각형만 보면 지도 안으로 보인다
  if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(ex) || !std::isfinite(ey)) {
    return false;
  }
  if (!ensureContains(std::min(ox, ex), std::min(oy, ey), std::max(ox, ex), std::max(oy, ey))) {
    return false;
  }
  int x = cellX(ox);
  int y = cellY(oy);
  const int end_x = cellX(ex);
  const int end_y = cellY(ey);
  // Bresenham. 끝 칸은 빼고 지나간 칸만 빈 곳으로 본다 (끝 칸은 벽이거나, 빔이 닿지 않았으면 모른다)
  const int dx = std::abs(end_x - x);
  const int dy = -std::abs(end_y - y);
  const int step_x = x < end_x ? 1 : -1;
  const int step_y = y < end_y ? 1 : -1;
  int error = dx + dy;
  while (x != end_x || y != end_y) {
    update(x, y, params_.miss_log_odds);
    const int doubled = 2 * error;
    if (doubled >= dy) {error += dy; x += step_x;}
    if (doubled <= dx) {error += dx; y += step_y;}
  }
  if (hit) {update(end_x, end_y, params_.hit_log_odds);}
  return true;
}

std::vector<int8_t> LogOddsGrid::toOccupancy() const
{
  std::vector<int8_t> data(log_odds_.size(), -1);
  for (size_t i = 0; i < log_odds_.size(); ++i) {
    if (!observed_[i]) {continue;}
    const double probability = 1.0 - 1.0 / (1.0 + std::exp(static_cast<double>(log_odds_[i])));
    data[i] = static_cast<int8_t>(std::lround(probability * 100.0));
  }
  return data;
}

int LogOddsGrid::occupancyAt(double x, double y) const
{
  const double res = params_.resolution;
  if (empty() || !(x >= origin_x_ && x < origin_x_ + width_ * res && y >= origin_y_ && y < origin_y_ + height_ * res)) {
    return -1;
  }
  const int cx = cellX(x);
  const int cy = cellY(y);
  if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {return -1;}
  return toOccupancy()[static_cast<size_t>(cy) * width_ + cx];
}

}  // namespace tetra_grid_mapper
