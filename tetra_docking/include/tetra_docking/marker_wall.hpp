#pragma once

// 작업대 뒤 벽으로 도크 방향 재기 (마커 작업대 도킹, marker_wall_yaw). ROS 없이 테스트한다 (test/test_marker_wall.cpp)
//
// 실기 H 2026-12-22 13:15: 마커 도킹 축 방향을 등록 작업대 방향(지도)에서 odom 으로 옮겨 썼는데, 그 순간 AMCL 방향이 약 7 도 틀려
// 축 자체가 7 도 돌아 있었다. 로봇은 그 축에 맞춰 곧게 들어가(입구에서 -0.18 도, 범퍼 옆 -0.006 m) 작업대에는 7 도 비뚤게 섰다.
// 다리 사이 뒤 벽은 /scan_merge 에서 길이 0.85 m·RMS 4.5 mm 직선으로 보이고 양쪽 다리 안쪽 면과 1 도 안으로 같은 방향이라
// (같은 날 13:30 스캔: 벽 법선 -2.9 도, 다리 -3.1·-1.9 도) AMCL 과 상관없이 실제 작업대 방향을 준다.

#include <vector>

#include "tetra_docking/line_dock.hpp"

namespace tetra_docking
{

struct WallHeadingParams
{
  /** 벽으로 볼 가장 짧은 선분 (m) */
  double min_length{0.4};
  /** 등록 방향에 수직인 선에서 이보다 더 돌아간 선분은 벽이 아니다 (rad) */
  double max_angle{0.26};
  /** 선분 가운데가 등록 도크 자세 앞(작업대 쪽) 이 범위 안이어야 한다 (m) */
  double min_ahead{0.2};
  double max_ahead{2.5};
  /** 선분 가운데가 등록 축에서 옆으로 이보다 멀면 다른 벽이다 (m) */
  double max_lateral{0.6};
};

struct WallHeading
{
  bool found{false};
  /** 등록 방향에서 벽 법선(벽을 마주 보는 방향)까지 돌린 각 (rad, 반시계 +) */
  double offset{0.0};
  double length{0.0};
  double rms{0.0};
  Point2 middle;
};

/**
 * @param segments 등록 도크 자세 기준 프레임(+x 작업대 쪽, 앞으로 도킹하는 로봇이 도킹을 마쳤을 때 보는 쪽)의 선분
 * @returns 조건에 맞는 가장 긴 선분의 방향
 */
WallHeading wallHeading(const std::vector<LineSegment> & segments, const WallHeadingParams & params);

// 다리 사이 가운데 재기 (marker_pocket_center). 실기 H 2026-12-22 13:57: 마커 + 카메라 영점(y +40 mm)으로 구한 도크 자세가
// 다리 사이 가운데보다 약 9 cm 왼쪽이라 로봇이 ㄷ 자 작업대 왼쪽 다리를 밀며 들어갔다(범퍼가 안 눌려 실패, 바퀴가 헛돌아 방향 30 도 어긋남).
// 같은 스캔으로 잰 다리 안쪽 면: 등록 자세 기준 왼쪽 +0.47 m, 오른쪽 -0.555 m (폭 1.02 m, 가운데 오른쪽 4 cm).
// 마커는 도킹마다 좌우가 흔들리고 영점이 얼마인지도 작업대마다 다르다. 다리는 라이다로 mm 단위로 보인다.
struct PocketCenterParams
{
  /** 두 다리 안쪽 면 사이 간격 (m, pocket_inner_width) */
  double inner_width{1.0};
  /** 잰 간격이 inner_width 와 이만큼 넘게 다르면 다리 짝이 아니다 (m) */
  double max_width_error{0.08};
  /** 다리로 볼 가장 짧은 선분 (m). 입구 앞에서는 다리 안쪽 면이 비스듬히 보여 짧다 */
  double min_leg_length{0.12};
  /** 축(벽 법선)과 이보다 더 돌아간 선분은 다리가 아니다 (rad) */
  double max_leg_angle{0.2};
  /** 가운데가 등록 축에서 이보다 멀면 다른 물체로 본다 (m) */
  double max_center_offset{0.25};
};

struct PocketCenter
{
  bool found{false};
  /** 벽 방향으로 돌린 등록 자세 기준, 다리 사이 가운데의 좌우 (m, 왼쪽 +) */
  double lateral{0.0};
  double width{0.0};
  double left{0.0};
  double right{0.0};
};

/**
 * @param segments wallHeading 과 같은 등록 도크 자세 기준 프레임의 선분
 * @param wall wallHeading 결과. 그 법선을 축으로 보고 벽보다 앞(입구 쪽)의 다리만 본다
 */
PocketCenter pocketCenter(const std::vector<LineSegment> & segments, const WallHeading & wall, const PocketCenterParams & params);

}  // namespace tetra_docking
