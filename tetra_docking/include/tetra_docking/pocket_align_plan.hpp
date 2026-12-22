#pragma once

// 리프트 포트(ㄷ 자) 입구 앞 정렬의 계산 (ROS 없이 테스트한다: test/test_pocket_align_plan.cpp). 로봇을 모는 쪽은 src/lift_pocket_align.cpp
//
// 포트 다리 사이 여유가 로봇 양옆 4~5 cm 뿐이라(M) 도킹 서버의 graceful 제어기가 비스듬히 들어가며 옆 오차를 줄이게 두면
// 입구에서 다리에 걸린다 (실기 M 2026-12-15: staging 이 AMCL 기준이라 축에서 약 10 cm 옆, 입구에서 여유 -6 cm 로 멈춤).
// 그래서 들어가기 전에 스캔으로 잰 포트 축 위, 입구 앞 자리로 먼저 곧게 서고(제자리 회전 → 직진 → 제자리 회전),
// 멈춰서 다시 재 축에서 벗어난 만큼이 허용 안일 때만 들어간다. 좌표는 모두 포트 입구 프레임(입구 가운데, +x 포트 안쪽)이다.

#include "tetra_docking/pocket_detection.hpp"

namespace tetra_docking
{

struct PocketAlignParams
{
  /** 정렬할 자리: 로봇 앞 끝이 입구에서 이만큼 앞 (m). 제자리에서 조금 돌아도 외곽이 다리 앞 면에 닿지 않아야 한다 */
  double approach_distance{0.30};
  /** 로봇 앞 끝 (base 기준 m, footprint front) */
  double front{0.22};
  /** 이보다 정렬 자리에 가까이(또는 더 안쪽에) 서 있으면 앞으로 비스듬히 갈 거리가 모자라 뒤로 물러나 다시 선다 (m) */
  double min_forward_run{0.15};
  /** 그때 물러날 거리 (m, 축 방향) */
  double back_off{0.25};
  /** 멈춰서 다시 쟀을 때 이 안이면 정렬된 것으로 본다 (축에서 옆으로 m, 축과의 각 rad) */
  double accept_lateral{0.02};
  double accept_yaw{0.03};
};

/** 들어가기 전에 정렬할 수 있는 자리인지: 앞 끝이 아직 입구 margin 앞이어야 한다. 이미 들어가 있으면 그대로 들어간다 */
bool canAlignBeforeEntry(const PocketPose & robot_in_pocket, double front, double margin);

/** 축에서 벗어난 정도가 허용 안인지 */
bool pocketAligned(const PocketPose & robot_in_pocket, const PocketAlignParams & params);

/**
 * 이번에 몰고 갈 자리 (포트 입구 프레임). 축 위(y 0), 방향 0.
 * 정렬 자리보다 min_forward_run 넘게 뒤에 있으면 그 자리로 비스듬히 앞으로 가고,
 * 아니면(가깝거나 더 안쪽) 지금 자리에서 back_off 만큼 뒤로 물러난 축 위 자리로 간다 (옆으로만 조금 가는 제자리 회전 ±90° 를 피한다)
 */
PocketPose pocketAlignTarget(const PocketPose & robot_in_pocket, const PocketAlignParams & params);

/**
 * 서버 재시도(resetApproach)를 staging 으로 돌아가지 않고 지금 자리에서 해도 되는지.
 * 앞 끝이 아직 입구 앞(margin)이고, 입구에서 max_back 안, 축에서 max_lateral·max_yaw 안이어야 한다.
 * 실기 H 2026-12-22 12:41: 정렬 실패 뒤 로봇은 staging 보다 8 cm 뒤에 있었고, Jazzy 는 후진 제어로 앞쪽 staging 에 가려다
 * 돌기만 하다 60 초(Timed out resetting dock approach)를 넘겼다
 */
/**
 * 정렬 주행이 나아가고 있는지: 마지막으로 나아간 자세에서 min_move(m) 또는 min_turn(rad) 넘게 움직였는가.
 * 무거운 H 는 아주 작은 회전 명령(최소 0.05 rad/s)에 돌지 않고 서 있어, 0.7 도 허용을 못 맞춘 채 정렬 시간(35 s)이 다 갔다 (실기 2026-12-22 12:55)
 */
bool alignProgressed(const PocketPose & from, const PocketPose & now, double min_move, double min_turn);

bool canRetryBeforeEntry(
  const PocketPose & robot_in_pocket, double front, double margin, double max_back, double max_lateral, double max_yaw);

}  // namespace tetra_docking
