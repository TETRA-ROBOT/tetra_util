#pragma once

// 라이다 직선 도킹 (detection_source: lidar_line) 의 순수 계산. ROS 없이 테스트한다 (test/test_line_dock.cpp)
//
// 2D 스캔에서 도킹 판·벽면 같은 곧은 선분을 찾고(길이 범위 안), 그 선분을 기준으로 사용자가 정한 자리를 도크 자세로 삼는다:
//   - 기준점: 선분 가운데
//   - distance: 선분에서 로봇 쪽 법선 방향으로 떨어진 거리 (도킹을 마친 base_link 까지)
//   - lateral: 선분을 마주 본 로봇의 왼쪽(+)으로 옮기는 거리
//   - yaw: 마주 보는 방향에서 더 돌리는 각 (rad, 반시계 +)
// 후진 도킹(M) 이면 로봇은 선분을 등진다 (도크 자세 yaw 에 pi 를 더한다).
// 여러 선분이 보이면 그 도크 자세가 기준(지난 검출이나 등록된 도킹 위치)에 가장 가까운 것을 고른다.

#include <cstddef>
#include <vector>

#include "tetra_docking/pocket_detection.hpp"

namespace tetra_docking
{

using PlanarPose = PocketPose;

struct LineSegment
{
  Point2 start;
  Point2 end;
  std::size_t points{0};
  /** 맞춘 직선에서 점들의 RMS 거리 (m) */
  double rms{0.0};
  double length() const;
};

struct LineExtractionParams
{
  /** 이웃 점 사이가 이보다 멀면 다른 물체로 본다 (m) */
  double max_gap{0.08};
  /** 양 끝을 잇는 선에서 이보다 먼 점이 있으면 그 점에서 나눈다 (m) */
  double split_distance{0.02};
  std::size_t min_points{8};
  double min_length{0.3};
  double max_length{1.2};
  /** 맞춘 직선에서 RMS 거리가 이보다 크면 직선이 아니다 (m) */
  double max_rms{0.015};
};

/**
 * 스캔 순서대로 놓인 점(같은 평면 프레임)에서 길이 범위 안의 곧은 선분을 찾는다 (끊긴 곳에서 나눈 뒤 split-and-merge 의 split)
 * @param points 스캔 각도 순서의 점. NaN·무한대는 미리 뺀다
 */
std::vector<LineSegment> extractLineSegments(const std::vector<Point2> & points, const LineExtractionParams & params);

struct LineDockOffset
{
  double distance{0.5};
  double lateral{0.0};
  double yaw{0.0};
  /** 후진 도킹 (로봇이 선분을 등지고 선다) */
  bool backwards{false};
};

/**
 * @param segment 찾은 선분
 * @param viewpoint 센서 위치 (같은 프레임). 법선을 센서 쪽으로 정한다
 * @returns 도크 자세 (도킹을 마친 base_link 자세)
 */
PlanarPose dockPoseFromLine(const LineSegment & segment, const Point2 & viewpoint, const LineDockOffset & offset);

/**
 * @param candidates 선분마다 구한 도크 자세
 * @param reference 기대하는 도크 자세 (지난 검출, 없으면 등록된 도킹 위치)
 * @param max_distance 이보다 먼 후보는 버린다 (m)
 * @param max_yaw 방향이 이보다 다르면 버린다 (rad)
 * @returns 가장 가까운 후보의 번호, 없으면 -1
 */
int closestLineDock(
  const std::vector<PlanarPose> & candidates, const PlanarPose & reference, double max_distance, double max_yaw);

/**
 * 지난 값과 새 검출을 섞는다 (선분 끝점이 스캔마다 1~2 cm 흔들린다). coef 1 이면 새 값 그대로
 */
PlanarPose blendPose(const PlanarPose & previous, const PlanarPose & next, double coef);

}  // namespace tetra_docking
