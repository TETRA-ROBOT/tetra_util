// 알려진 자세로 2D 스캔을 쌓아 점유 격자를 만든다 (mapping with known poses).
// 3D SLAM(Cartographer 3D, LIO-SAM)은 자세는 좋지만 Nav2·관제가 쓰는 2D 지도를 바로 내지 않는다.
// SLAM 이 낸 map→odom 으로 2D 라이다 빔을 지도에 그려 넣어, 빈 곳(빔이 지나간 칸)과 벽(빔이 닿은 칸)을 함께 얻는다.
// ROS 를 모르는 순수 계산이라 단위 테스트로 확인한다 (test/test_log_odds_grid.cpp).
#ifndef TETRA_GRID_MAPPER__LOG_ODDS_GRID_HPP_
#define TETRA_GRID_MAPPER__LOG_ODDS_GRID_HPP_

#include <cstdint>
#include <vector>

namespace tetra_grid_mapper
{

struct GridParams
{
  double resolution = 0.05;
  // 한 번 지나갈 때 더하는 값 (log-odds). 빈 곳은 여러 번 지나가야 확정되고, 벽은 두세 번 닿으면 확정된다
  float hit_log_odds = 0.85f;
  float miss_log_odds = -0.4f;
  // 오래 서 있어도 한쪽으로 끝없이 쌓이지 않게 자른다. 사람이 지나간 자리가 다시 비워질 수 있어야 한다
  float min_log_odds = -2.0f;
  float max_log_odds = 3.5f;
  // 지도가 커질 때 한 번에 늘리는 여백 (m). 칸마다 늘리면 복사가 잦다
  double grow_margin = 10.0;
  // 지도 한 변의 최대 길이 (m). SLAM 이 발산해 자세가 멀리 튀면 그 자리까지 지도를 늘리다 메모리가 바닥났다 (bad_alloc).
  // 0.05 m 칸에서 300 m 면 6000 x 6000 칸, 약 180 MB 다
  double max_extent = 300.0;
};

class LogOddsGrid
{
public:
  explicit LogOddsGrid(const GridParams & params);

  // 센서 원점 (ox, oy)에서 끝점 (ex, ey)까지 빔 하나. hit 이면 끝 칸을 벽으로, 아니면 끝 칸까지 빈 곳으로만 본다.
  // 좌표가 유한하지 않거나 지도가 max_extent 를 넘게 커져야 하면 넣지 않고 false
  bool insertRay(double ox, double oy, double ex, double ey, bool hit);

  // 이 사각형을 담아도 지도 한 변이 max_extent 를 넘지 않는지 (스캔 한 장을 넣기 전에 본다)
  bool canContain(double min_x, double min_y, double max_x, double max_y) const;

  // nav_msgs/OccupancyGrid 의 data 와 같은 값: 본 적 없는 칸 -1, 나머지는 점유 확률 0~100
  std::vector<int8_t> toOccupancy() const;

  int width() const {return width_;}
  int height() const {return height_;}
  double originX() const {return origin_x_;}
  double originY() const {return origin_y_;}
  double resolution() const {return params_.resolution;}
  double maxExtent() const {return params_.max_extent;}
  bool empty() const {return width_ == 0 || height_ == 0;}

  // 테스트용: 그 좌표 칸의 점유 확률 0~100, 본 적 없거나 지도 밖이면 -1
  int occupancyAt(double x, double y) const;

private:
  bool ensureContains(double min_x, double min_y, double max_x, double max_y);
  void update(int cx, int cy, float delta);
  int cellX(double x) const;
  int cellY(double y) const;

  GridParams params_;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  int width_ = 0;
  int height_ = 0;
  std::vector<float> log_odds_;
  std::vector<uint8_t> observed_;
};

}  // namespace tetra_grid_mapper

#endif  // TETRA_GRID_MAPPER__LOG_ODDS_GRID_HPP_
