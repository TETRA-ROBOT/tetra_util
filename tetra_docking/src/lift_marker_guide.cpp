// 작업대 도크를 카메라 마커로 찾을 때의 마지막 구간 (TetraLiftDock, detection_source: tag | aruco | ar_track_alvar)
//
// 마커는 작업대 안쪽 끝에 붙어 있어 들어갈수록 카메라에 가까워진다. 가까우면 영상보다 커져 일부만 보이거나 놓치고,
// 일부만 보인 마커 자세는 틀어진다 (H 작업대: 20 cm AR 마커, 도크 자리에서 카메라–마커 약 0.15 m). 그래서
//   1. 로봇–마커 거리가 marker_trust_distance 보다 가까우면 새 검출을 버리고 그 전에 믿은 도크 자세(도킹 서버 프레임, 보통 odom)로 간다.
//      마커가 안 보여도 같다. 도킹 목표마다(getRefinedPose 사이 2 s 넘음) 기억을 비운다.
//   2. marker_center 를 켜면 작업대 다리·벽 사이에서 스캔(pocket_scan_topic)으로 로봇 양옆 여유를 재 두 여유가 같아지게 도크 자세를 옆으로 옮긴다.
//      도크 자세 앞 marker_center_distance 안, 로봇이 도크와 marker_center_max_yaw 안으로 나란할 때만 재고, 못 재면 지난 값을 이어 쓴다.
// 계산은 marker_guide.hpp (test/test_marker_guide.cpp). 앞은 범퍼 접촉(bumper_as_contact)이 도착을 본다.
#include "tetra_docking/tetra_lift_dock.hpp"

#include <cmath>
#include <vector>

#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
// 가운데 맞추기에 쓰는 스캔이 이보다 오래되면 새로 재지 않는다 (s)
constexpr double kGuideScanTimeout = 0.5;
}  // namespace

void TetraLiftDock::configureMarkerGuide(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  auto declare = [&](const std::string & key, const rclcpp::ParameterValue & value) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, value);
      return node->get_parameter(name + "." + key);
    };
  marker_guide_.trust_distance = declare("marker_trust_distance", rclcpp::ParameterValue(0.0)).as_double();
  marker_guide_.center = declare("marker_center", rclcpp::ParameterValue(false)).as_bool();
  marker_guide_.side_reach = declare("marker_center_side_reach", rclcpp::ParameterValue(0.35)).as_double();
  marker_guide_.center_distance = declare("marker_center_distance", rclcpp::ParameterValue(1.2)).as_double();
  marker_guide_.max_shift = declare("marker_center_max_shift", rclcpp::ParameterValue(0.10)).as_double();
  marker_guide_.filter_coef = declare("marker_center_filter_coef", rclcpp::ParameterValue(0.3)).as_double();
  marker_guide_.max_yaw_error = declare("marker_center_max_yaw", rclcpp::ParameterValue(0.26)).as_double();
  if (marker_guide_.center && scan_topic_.empty()) {
    RCLCPP_WARN(node->get_logger(), "%s.marker_center needs pocket_scan_topic; not centering", name.c_str());
    marker_guide_.center = false;
  }
  configureMarkerWall(node, name);
  configureMarkerHeadingPriority(node, name);
}

bool TetraLiftDock::scanNeeded(DetectionSource source) const
{
  return source == DetectionSource::kLidar || (isMarkerSource(source) && (marker_guide_.center || marker_wall_));
}

void TetraLiftDock::resetMarkerGuide()
{
  marker_dock_valid_ = false;
  marker_shift_.reset();
}

bool TetraLiftDock::chooseMarkerDock(
  geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::PoseStamped & detected, bool seen, double marker_distance)
{
  if (seen && markerTrusted(marker_distance, marker_guide_)) {
    // 멀리서 본 마커의 방향 흔들림이 비뚤게 들어가는 원인인지 보려고 남긴다 (실기 H 2026-12-22, 양옆 여유 6.6 cm)
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000,
      "Lift dock: marker %.2f m away, dock pose (%.3f, %.3f) yaw %.1f deg in %s", marker_distance,
      detected.pose.position.x, detected.pose.position.y, tf2::getYaw(detected.pose.orientation) * 180.0 / M_PI,
      detected.header.frame_id.c_str());
    pose = detected;
    marker_dock_ = detected;
    marker_dock_valid_ = true;
    return true;
  }
  const bool remembered = marker_guide_.trust_distance > 0.0 && marker_dock_valid_ &&
    marker_dock_.header.frame_id == pose.header.frame_id;
  if (remembered) {
    if (seen) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "Lift dock: marker %.2f m away is too close to trust; using the dock pose seen before", marker_distance);
    }
    pose = marker_dock_;
    pose.header.stamp = node_->now();
    return true;
  }
  if (seen) {
    // 처음부터 가까이 서 있으면 믿을 검출이 없다. 예전처럼 그 검출로 간다
    pose = detected;
    return true;
  }
  return false;
}

void TetraLiftDock::centerMarkerDock(geometry_msgs::msg::PoseStamped & pose)
{
  if (!marker_guide_.center) {
    return;
  }
  const PocketPose dock{pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation)};
  sensor_msgs::msg::LaserScan::SharedPtr scan;
  bool fresh = false;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan = latest_scan_;
    fresh = scan && (node_->now() - latest_scan_received_).seconds() <= kGuideScanTimeout;
  }
  // 다리 사이에서 어디로 얼마나 틀어져 있었는지 실패 뒤에 알 수 있게 1 초마다 남긴다 (실기 H 2026-12-22 905 두 번)
  PocketPose robot;
  if (!lookupPose2d(pose.header.frame_id, base_frame_id_, robot)) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000, "Lift dock guide: no robot pose; not centering");
  } else {
    const PocketPose robot_in_dock = composePose(invertPose(dock), robot);
    std::vector<Point2> points;
    if (!fresh || !scanPointsInBase(*scan, points)) {
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Lift dock guide: robot %.3f m before dock, %.3f m left, yaw %.1f deg; no fresh scan, shift %.3f m",
        -robot_in_dock.x, robot_in_dock.y, robot_in_dock.yaw * 180.0 / M_PI, marker_shift_.value_or(0.0));
    } else {
      const SideClearance clearance =
        footprintClearance(points, footprint_, marker_guide_.side_reach, min_front_clearance_ + 0.10);
      const auto shift = centeringShift(clearance, robot_in_dock, marker_guide_);
      if (shift) {
        marker_shift_ = filterShift(marker_shift_, *shift, marker_guide_);
      }
      RCLCPP_INFO_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 1000,
        "Lift dock guide: robot %.3f m before dock, %.3f m left, yaw %.1f deg; side clearance left %.3f right %.3f m; "
        "shift %.3f m%s",
        -robot_in_dock.x, robot_in_dock.y, robot_in_dock.yaw * 180.0 / M_PI, clearance.left, clearance.right,
        marker_shift_.value_or(0.0), shift ? "" : " (not measured this cycle)");
    }
  }
  if (!marker_shift_) {
    return;
  }
  // 도크 왼쪽(+y) 방향으로 옮긴다. 방향은 그대로 둔다 (마커가 축 방향을 준다)
  pose.pose.position.x -= std::sin(dock.yaw) * *marker_shift_;
  pose.pose.position.y += std::cos(dock.yaw) * *marker_shift_;
}

}  // namespace tetra_docking
