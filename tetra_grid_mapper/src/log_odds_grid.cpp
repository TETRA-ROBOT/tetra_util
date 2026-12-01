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

void LogOddsGrid::ensureContains(double min_x, double min_y, double max_x, double max_y)
{
  const double res = params_.resolution;
  if (!empty() && min_x >= origin_x_ && min_y >= origin_y_ &&
    max_x < origin_x_ + width_ * res && max_y < origin_y_ + height_ * res)
  {
    return;
  }
  const double margin = params_.grow_margin;
  // 칸 경계에 맞춰 원점을 옮겨야 예전 칸이 정수 칸만큼만 밀린다
  double new_min_x = min_x - margin;
  double new_min_y = min_y - margin;
  double new_max_x = max_x + margin;
  double new_max_y = max_y + margin;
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
}

void LogOddsGrid::update(int cx, int cy, float delta)
{
  if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {return;}
  const size_t index = static_cast<size_t>(cy) * width_ + cx;
  log_odds_[index] = std::clamp(log_odds_[index] + delta, params_.min_log_odds, params_.max_log_odds);
  observed_[index] = 1;
}

void LogOddsGrid::insertRay(double ox, double oy, double ex, double ey, bool hit)
{
  ensureContains(std::min(ox, ex), std::min(oy, ey), std::max(ox, ex), std::max(oy, ey));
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
  const int cx = cellX(x);
  const int cy = cellY(y);
  if (empty() || cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {return -1;}
  return toOccupancy()[static_cast<size_t>(cy) * width_ + cx];
}

}  // namespace tetra_grid_mapper
