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
}

bool TetraLiftDock::scanNeeded(DetectionSource source) const
{
  return source == DetectionSource::kLidar || (isMarkerSource(source) && marker_guide_.center);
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
  PocketPose robot;
  std::vector<Point2> points;
  if (fresh && lookupPose2d(pose.header.frame_id, base_frame_id_, robot) && scanPointsInBase(*scan, points)) {
    const SideClearance clearance =
      footprintClearance(points, footprint_, marker_guide_.side_reach, min_front_clearance_ + 0.10);
    const PocketPose robot_in_dock = composePose(invertPose(dock), robot);
    const auto shift = centeringShift(clearance, robot_in_dock, marker_guide_);
    if (shift) {
      marker_shift_ = filterShift(marker_shift_, *shift, marker_guide_);
      RCLCPP_DEBUG(
        node_->get_logger(), "Lift dock: side clearance left %.3f right %.3f m, shifting dock %.3f m",
        clearance.left, clearance.right, *marker_shift_);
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
