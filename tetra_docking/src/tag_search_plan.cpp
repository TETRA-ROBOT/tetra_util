// 태그 탐색의 계산과 상태 (ROS 없이 테스트한다: test/test_tag_search_plan.cpp). 로봇에 명령을 내는 쪽은 tag_search.cpp
#include "tetra_docking/tag_search_plan.hpp"

#include <algorithm>
#include <cmath>

#include "angles/angles.h"

namespace tetra_docking
{

SearchStepCommand planSearchStep(double yaw, double origin_yaw, int step, double search_angle, double search_speed)
{
  const double targets[kSearchStepCount] = {search_angle, -search_angle, 0.0};
  const double error = angles::normalize_angle(origin_yaw + targets[step] - yaw);
  SearchStepCommand command;
  if (std::abs(error) < kSearchAngleTolerance) {
    command.next_step = step + 1;
    return command;
  }
  command.angular_velocity = std::copysign(search_speed, error);
  command.next_step = step;
  return command;
}

std::optional<double> centeringVelocity(double tag_x, double tag_forward, double search_speed)
{
  if (tag_forward <= 0.0) {
    return std::nullopt;
  }
  const double bearing = tag_x / tag_forward;
  if (std::abs(bearing) <= kCenteredBearing) {
    return std::nullopt;
  }
  // 시계 방향(음수)으로 돌면 카메라가 앞을 보든 뒤를 보든 시야가 영상 오른쪽으로 옮겨간다
  return -std::copysign(search_speed, bearing);
}

void SearchLook::reset()
{
  *this = SearchLook();
}

bool SearchLook::due(double offset, bool at_turn_point, double look_step) const
{
  if (!looked_) {
    return true;
  }
  const double beyond = std::max(offset - max_offset_, min_offset_ - offset);
  return beyond >= (at_turn_point ? look_step * kLookTurnPointRatio : look_step);
}

void SearchLook::begin(double offset, double now, double look_time)
{
  min_offset_ = looked_ ? std::min(min_offset_, offset) : offset;
  max_offset_ = looked_ ? std::max(max_offset_, offset) : offset;
  looked_ = true;
  until_ = now + look_time;
}

bool DetectionStall::stalled(int64_t detection_stamp_ns, double now, double limit)
{
  if (detection_stamp_ns != stamp_ns_) {
    stamp_ns_ = detection_stamp_ns;
    changed_at_ = now;
  }
  return now - changed_at_ > limit;
}

void TagSearchState::reset()
{
  seen_ = false;
  active_ = false;
  sweep_started_ = false;
  step_ = 0;
}

void TagSearchState::markSeen()
{
  seen_ = true;
  active_ = false;
}

void TagSearchState::beginSweep(double origin_yaw)
{
  active_ = true;
  sweep_started_ = true;
  origin_yaw_ = origin_yaw;
}

bool TagSearchState::needsConfirmation(bool search_enabled, bool yaw_lock_enabled) const
{
  if (!search_enabled && !yaw_lock_enabled) {
    return false;
  }
  return !seen_;
}

LostTagAction decideLostTag(
  double remaining, double since_detection, double blind_distance, double blind_timeout,
  double reacquire_distance, double reacquire_time, bool keep_last_pose)
{
  // 계속 진입: 도크는 이번 도킹에서 멈춰 서서 확인한 자리라, 잠깐 가려지거나 시야 밖으로 빠졌다고 접근을 버리지 않는다.
  // 예전에는 4 초(reacquire_time) 안에 다시 못 보면 904 로 끝나 도크 앞에서 멈췄다
  if (keep_last_pose) {
    since_detection = 0.0;
  }
  if (since_detection > blind_timeout) {
    return LostTagAction::kFail;
  }
  if (blind_distance > 0.0 && remaining <= blind_distance) {
    return LostTagAction::kBlind;
  }
  // 계속 진입은 reacquire_distance(M 0.8 m) 밖에서 놓쳐도 버리지 않는다: 처음에 마커를 봤다면 충전기는 그 자리에 있고,
  // 빛 반사나 가까워져 마커가 화면보다 커진 것으로 안 보일 수 있다 (사용자 2026-12-22). 엉뚱하게 먼 자리만 거른다
  if (keep_last_pose) {
    return remaining <= kLostTagContinueMaxDistance ? LostTagAction::kReacquire : LostTagAction::kFail;
  }
  // 비스듬히 접근하다 태그가 화면 옆으로 빠진 경우: 마지막 자세(odom)는 놓치기 직전의 실제 도크라 그쪽으로 몰면
  // 제어기가 방향을 틀어 태그가 다시 들어온다. 오래 못 찾으면 안 보이는 채로 멀리 가지 않게 멈춘다
  if (reacquire_distance > 0.0 && remaining <= reacquire_distance && since_detection <= reacquire_time) {
    return LostTagAction::kReacquire;
  }
  return LostTagAction::kFail;
}

bool shouldPauseForLostTag(int pauses_done, bool paused_this_loss, double remaining, double blind_distance)
{
  return !paused_this_loss && pauses_done < kLostTagPausesPerDocking && remaining > blind_distance;
}

double creepTargetDepth(double robot_depth, double lead)
{
  // 도크 축의 부호(앞으로·뒤로 도킹)와 상관없이 도크 자세 쪽으로 lead 만큼만 당긴다
  if (std::abs(robot_depth) <= lead) {
    return 0.0;
  }
  return robot_depth - std::copysign(lead, robot_depth);
}

bool canRetryInPlace(const ApproachLineOffset & offset, double staging_distance, double heading_limit)
{
  // 2 cm 는 staging 도착 허용치 안에서 조금 가까이 선 경우
  return offset.front >= staging_distance - 0.02 &&
         offset.front <= staging_distance + kRetryInPlaceBeyondStaging &&
         std::abs(offset.lateral) <= kRetryInPlaceLateral &&
         std::abs(offset.heading) <= heading_limit;
}

}  // namespace tetra_docking
