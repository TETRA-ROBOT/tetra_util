// 작업대 카메라 마커 도킹의 입구 앞 정렬 (TetraLiftDock, detection_source: tag | aruco | ar_track_alvar, marker_align: true)
//
// 실기 H 2026-12-22 (작업대 4, 20 cm AR 마커, 다리 사이 1.00 m, 로봇 0.868 m → 양옆 6.6 cm):
// 2 m 에서 본 마커 방향이 한 장마다 7~9 도 흔들려 도크 축이 접근 지점에서 옆 13~37 cm 로 옮겨 다녔고,
// graceful 제어기가 1.3 m 안에서 그만큼을 맞추려 28 도까지 꺾어 다리 끝에 부딪쳤다 (범퍼 0.72 m 앞, 재시도는 충돌).
// 그래서 lidar 포트 정렬(lift_pocket_align.cpp)과 같은 순서로 몬다:
//   1. 초기 인식 동안 서서 새 마커 검출을 모아 도크 자세를 평균한다 (marker_dock_average.hpp). marker_use_registered_yaw 면
//      방향은 등록 작업대 방향이고 마커에서는 위치만 쓴다 (applyExternalDetection).
//   2. 평균 도크 자세에서 insert_depth 앞을 입구로 보고 alignBeforeEntry 로 축 위 입구 앞 자리에 곧게 선다 (회전 → 직진 → 회전, costmap 검사).
//   3. 다시 서서 모아 축에서 허용 안이면 정렬 끝. 그 마지막 평균 도크 자세를 고정하고 들어간다 (가까운 마커는 어차피 믿지 않는다).
// 서버 재시도는 초기 인식이 없어 정렬하지 않고, 고정한 도크 자세가 있으면 그대로 쓴다. 정렬이 실패해도 그때까지 모은 평균을 고정하고,
// 로봇이 입구 앞 축 근처면 staging 으로 돌아가지 않고 그 자리에서 다시 들어간다 (retryStagingHere).
// 등록 방향은 도킹 한 번 동안 처음 옮긴 값을 쓴다: 실기 H 2026-12-22 12:39 정렬 주행(0.25~0.34 m)마다 AMCL 이 map→odom 을 고쳐
// 축이 ±1.3 도 돌아, 매번 축 반대쪽 2~3 cm 로 보였다 (같은 정렬 안 흩어짐은 0.0 도). 몇 m 안의 odom 이 그보다 곧다.
// 입구는 등록·마커 어느 쪽에서도 정확히 모르므로 pocket_insert_depth 로 잡는다 (H: 실제 입구보다 약 0.12 m 바깥, 더 멀리서 선다).
#include "tetra_docking/tetra_lift_dock.hpp"

#include "angles/angles.h"
#include "opennav_docking_core/docking_exceptions.hpp"

namespace tetra_docking
{

// 새 도킹 목표면 평균·고정을 지운다. 서버 재시도면 고정한 도크 자세를 이어 쓴다 (정렬은 초기 인식이 없어 하지 않는다)
void TetraLiftDock::resetMarkerAlign(bool retry)
{
  if (!retry) {
    resetMarkerGuide();
    marker_locked_ = false;
  } else {
    marker_shift_.reset();
  }
  marker_average_.reset();
  marker_average_settle_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  resetPocketAlign(marker_align_enabled_);
}

// getStagingPose 가 받아 둔 등록 작업대 자세의 방향을 frame(도킹 서버 고정 프레임, 보통 odom)에서 구한다. 도킹 한 번 동안 처음 값을 쓴다.
// marker_wall_yaw 면 서서 마커를 모으는 동안 뒤 벽 방향을 재어 한 번 바꾼다 (lift_marker_wall.cpp). 바꾸면 등록 방향으로 모은 평균은 버린다
bool TetraLiftDock::registeredYawIn(const std::string & frame, double & yaw)
{
  if (registered_dock_.header.frame_id.empty()) {
    return false;
  }
  if (!registered_yaw_fixed_ || registered_yaw_frame_ != frame) {
    try {
      const auto registered = tf2_buffer_->transform(registered_dock_, frame, tf2::durationFromSec(0.1));
      registered_fixed_pose_ = {registered.pose.position.x, registered.pose.position.y, tf2::getYaw(registered.pose.orientation)};
      registered_yaw_fixed_ = registered_fixed_pose_.yaw;
      registered_yaw_frame_ = frame;
      wall_yaw_locked_ = false;
      pocket_center_locked_ = false;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000, "Lift dock: registered workstation pose to %s failed: %s",
        frame.c_str(), ex.what());
      return false;
    }
  }
  // 움직이는 동안의 스캔은 TF 와 시각이 어긋나므로 입구 앞 정렬에서 서 있을 때만 잰다 (들어가는 중에는 바꾸지 않는다)
  // 다리 사이 가운데도 같은 스캔으로 재 한 번 고정한다. 바꾸면 그 전에 모은 마커 평균은 버린다
  WallHeading wall;
  PocketCenter center;
  if (marker_wall_ && (!wall_yaw_locked_ || (marker_pocket_center_ && !pocket_center_locked_)) && markerAligning() &&
    pocket_align_.stage != PocketAlignStage::kDriving && measureWorkstation(frame, registered_fixed_pose_, wall, center))
  {
    if (!wall_yaw_locked_) {
      registered_yaw_fixed_ = angles::normalize_angle(registered_fixed_pose_.yaw + wall.offset);
      wall_yaw_locked_ = true;
      // 범퍼가 닿을 때 base 가 벽에서 얼마인지 남기려고 기억한다 (lift_bumper.cpp logWallDistance)
      wall_point_fixed_ = composePose(registered_fixed_pose_, PocketPose{wall.middle.x, wall.middle.y, wall.offset});
      marker_average_.reset();
      RCLCPP_INFO(
        node_->get_logger(),
        "Lift dock: workstation wall %.2f m long %.2f m ahead (rms %.4f m) turns the registered heading by %.1f deg; "
        "using the wall heading %.1f deg in %s",
        wall.length, wall.middle.x, wall.rms, angles::to_degrees(wall.offset), angles::to_degrees(*registered_yaw_fixed_), frame.c_str());
    }
    if (center.found && !pocket_center_locked_) {
      // 벽 방향으로 돌린 등록 자세에서 좌우로 center.lateral 인 점. 축 방향은 고정한 방향
      const PocketPose turned = composePose(registered_fixed_pose_, PocketPose{0.0, 0.0, wall.offset});
      pocket_axis_fixed_ = composePose(turned, PocketPose{0.0, center.lateral, 0.0});
      pocket_axis_fixed_.yaw = *registered_yaw_fixed_;
      pocket_center_locked_ = true;
      marker_average_.reset();
      RCLCPP_INFO(
        node_->get_logger(), "Lift dock: centring the dock pose between the workstation legs (%+.3f m from the registered axis)",
        center.lateral);
    }
  }
  yaw = *registered_yaw_fixed_;
  return true;
}

// true 면 아직 정렬하는 중이라 이번 주기는 도크 자세를 내지 않는다 (서버는 초기 인식에 머문다)
bool TetraLiftDock::alignToMarker(
  const geometry_msgs::msg::PoseStamped & detected, bool seen, bool fresh, double marker_distance, const rclcpp::Time & now)
{
  auto & a = pocket_align_;
  if (!marker_align_enabled_ || a.stage == PocketAlignStage::kDone) {
    return false;
  }
  const bool trusted = markerTrusted(marker_distance, marker_guide_);
  if (fresh && trusted && a.stage != PocketAlignStage::kDriving) {
    // 정렬 코드가 멈춰 설 때마다(settle_started) 새로 모은다: 움직이며 본 검출은 섞지 않는다
    if (a.stage == PocketAlignStage::kSettling && a.settle_started != marker_average_settle_) {
      marker_average_.reset();
      marker_average_settle_ = a.settle_started;
    }
    marker_average_.add({detected.pose.position.x, detected.pose.position.y, tf2::getYaw(detected.pose.orientation)});
    ++pocket_detections_;
  }
  if (marker_average_.count() == 0) {
    if (seen && !trusted) {
      RCLCPP_INFO(
        node_->get_logger(), "Lift dock: marker %.2f m away is too close to line up from; entering without aligning", marker_distance);
      a.stage = PocketAlignStage::kDone;
      return false;
    }
    return true;
  }
  if (a.stage != PocketAlignStage::kDriving) {
    pocket_in_fixed_ = composePose(marker_average_.mean(), PocketPose{-insert_depth_, 0.0, 0.0});
  }
  PocketPose robot;
  if (!lookupPose2d(detected.header.frame_id, base_frame_id_, robot)) {
    return true;
  }
  const bool settling_before = a.stage == PocketAlignStage::kSettling;
  bool aligning = false;
  try {
    aligning = alignBeforeEntry(robot, now);
  } catch (const opennav_docking_core::FailedToControl &) {
    // 서버 재시도는 정렬 없이 들어간다. 한 장 검출보다 서서 모은 평균이 낫다
    lockMarkerAverage(detected, now);
    throw;
  }
  if (aligning) {
    if (settling_before && a.stage == PocketAlignStage::kDriving) {
      RCLCPP_INFO(
        node_->get_logger(), "Lift dock: %zu marker detections, dock spread %.3f m / %.1f deg",
        marker_average_.count(), marker_average_.positionSpread(), angles::to_degrees(marker_average_.yawSpread()));
    }
    return true;
  }
  // 정렬이 끝났다 (또는 이미 입구라 건너뛰었다). 멈춰서 충분히 모았으면 그 평균을 이번 도킹의 도크 자세로 고정한다
  lockMarkerAverage(detected, now);
  return false;
}

bool TetraLiftDock::markerAligning() const
{
  return marker_align_enabled_ && pocket_align_.stage != PocketAlignStage::kDone;
}

void TetraLiftDock::lockMarkerAverage(const geometry_msgs::msg::PoseStamped & detected, const rclcpp::Time & now)
{
  if (marker_average_.count() >= static_cast<std::size_t>(std::max(1, pocket_align_.settle_detections))) {
    const PocketPose dock = marker_average_.mean();
    marker_dock_ = detected;
    marker_dock_.header.stamp = now;
    marker_dock_.pose.position.x = dock.x;
    marker_dock_.pose.position.y = dock.y;
    marker_dock_.pose.position.z = 0.0;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, dock.yaw);
    marker_dock_.pose.orientation = tf2::toMsg(q);
    marker_dock_valid_ = true;
    marker_locked_ = true;
    resetAxisFollow();
    follow_lock_yaw_ = dock.yaw;
    RCLCPP_INFO(
      node_->get_logger(), "Lift dock: locked the dock pose (%.3f, %.3f) %.1f deg from %zu marker detections (spread %.3f m / %.1f deg)",
      dock.x, dock.y, angles::to_degrees(dock.yaw), marker_average_.count(), marker_average_.positionSpread(),
      angles::to_degrees(marker_average_.yawSpread()));
  }
}

// 서버 재시도의 staging: 마커 정렬을 쓰는 도킹에서 로봇이 아직 입구 앞, 등록 축 근처면 지금 자리를 staging 으로 준다.
// Jazzy resetApproach 는 후진 제어로 staging 에 가는데, 정렬 뒤 로봇은 staging 보다 조금 뒤에 서 있곤 해 앞쪽 staging 으로
// 후진하려 돌기만 하다 60 초를 넘겼다 (실기 H 2026-12-22 12:41). 판단은 canRetryBeforeEntry (pocket_align_plan.cpp)
bool TetraLiftDock::retryStagingHere(
  const geometry_msgs::msg::Pose & dock, const std::string & frame, geometry_msgs::msg::PoseStamped & out)
{
  constexpr double kMaxBack = 1.2;
  constexpr double kMaxLateral = 0.15;
  constexpr double kMaxYaw = 0.15;
  if (!marker_align_enabled_ || detectionSource() == DetectionSource::kLidar ||
    detectionSource() == DetectionSource::kLidarLine)
  {
    return false;
  }
  PocketPose robot;
  if (!lookupPose2d(frame, base_frame_id_, robot)) {
    return false;
  }
  const PocketPose entrance = composePose(
    PocketPose{dock.position.x, dock.position.y, tf2::getYaw(dock.orientation)}, PocketPose{-insert_depth_, 0.0, 0.0});
  const PocketPose robot_in_pocket = composePose(invertPose(entrance), robot);
  if (!canRetryBeforeEntry(robot_in_pocket, footprint_.front, 0.02, kMaxBack, kMaxLateral, kMaxYaw)) {
    return false;
  }
  out.header.frame_id = frame;
  out.header.stamp = node_->now();
  out.pose.position.x = robot.x;
  out.pose.position.y = robot.y;
  out.pose.position.z = 0.0;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, robot.yaw);
  out.pose.orientation = tf2::toMsg(q);
  RCLCPP_INFO(
    node_->get_logger(), "Lift dock: retrying from here (front %.3f m before the entrance, %.3f m off, %.1f deg) instead of the staging pose",
    -(robot_in_pocket.x + footprint_.front), robot_in_pocket.y, angles::to_degrees(robot_in_pocket.yaw));
  return true;
}

}  // namespace tetra_docking
