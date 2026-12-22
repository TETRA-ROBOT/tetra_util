// 마커 작업대 도킹의 축 방향을 뒤 벽으로 잰다 (TetraLiftDock, marker_use_registered_yaw + marker_wall_yaw, 계산 marker_wall.hpp)
//
// marker_use_registered_yaw 는 멀리서 7~9 도 흔들리는 마커 방향 대신 등록 작업대 방향을 쓰는데, 그 방향은 지도 값이라
// odom 으로 옮길 때 AMCL 방향 오차를 그대로 물려받는다 (실기 H 2026-12-22 13:15: 약 7 도, 로봇이 그 축대로 곧게 들어가 비뚤게 섰다).
// 그래서 도킹마다 서서 마커를 모으는 동안 pocket_scan_topic 에서 등록 자세 앞의 벽 선분을 찾아, 그 법선을 이번 도킹의 방향으로 쓴다.
// 벽을 못 찾으면 예전처럼 등록 방향이다. 앞으로 도킹하는 로봇만 (벽이 도킹을 마친 로봇 앞).
#include "tetra_docking/tetra_lift_dock.hpp"

#include <algorithm>

#include "angles/angles.h"
#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
// 서서 모으는 동안 스캔은 10 Hz 쯤 온다. 이보다 오래된 스캔은 로봇이 움직인 뒤일 수 있다
constexpr double kWallScanTimeout = 0.5;
}  // namespace

void TetraLiftDock::configureMarkerWall(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  auto declare = [&](const std::string & key, const rclcpp::ParameterValue & value) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, value);
      return node->get_parameter(name + "." + key);
    };
  marker_wall_ = declare("marker_wall_yaw", rclcpp::ParameterValue(false)).as_bool();
  marker_wall_params_.min_length = declare("marker_wall_min_length", rclcpp::ParameterValue(0.4)).as_double();
  marker_wall_params_.max_angle = declare("marker_wall_max_diff", rclcpp::ParameterValue(0.26)).as_double();
  // 다리 사이 가운데에 좌우를 맞춘다 (marker_wall.hpp pocketCenter). 뒤 벽을 같이 찾아야 해서 marker_wall_yaw 가 켜져 있어야 한다
  marker_pocket_center_ = declare("marker_pocket_center", rclcpp::ParameterValue(false)).as_bool();
  marker_pocket_params_.inner_width = pocket_params_.inner_width;
  marker_pocket_params_.max_center_offset = declare("marker_pocket_center_max_offset", rclcpp::ParameterValue(0.25)).as_double();
  if (marker_wall_ && scan_topic_.empty()) {
    RCLCPP_WARN(node->get_logger(), "%s.marker_wall_yaw needs pocket_scan_topic; using the registered heading", name.c_str());
    marker_wall_ = false;
  }
  if (marker_pocket_center_ && !marker_wall_) {
    RCLCPP_WARN(node->get_logger(), "%s.marker_pocket_center needs marker_wall_yaw; keeping the marker position", name.c_str());
    marker_pocket_center_ = false;
  }
}

// 이번 도킹의 등록 자세(frame) 기준으로 뒤 벽 법선과 다리 사이 가운데를 잰다. 벽을 찾으면 true (가운데는 center.found)
bool TetraLiftDock::measureWorkstation(
  const std::string & frame, const PocketPose & registered, WallHeading & wall, PocketCenter & center, bool quiet)
{
  sensor_msgs::msg::LaserScan::SharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (!latest_scan_ || (node_->now() - latest_scan_received_).seconds() > kWallScanTimeout) {
      return false;
    }
    scan = latest_scan_;
  }
  PocketPose robot;
  std::vector<Point2> points;
  if (!lookupPose2d(frame, base_frame_id_, robot) || !scanPointsInBase(*scan, points)) {
    return false;
  }
  // 스캔 순서를 지킨 채 등록 자세 기준으로 옮긴다 (선분 찾기는 이웃 점을 잇는다)
  const PocketPose base_in_registered = composePose(invertPose(registered), robot);
  for (auto & point : points) {
    const PocketPose moved = composePose(base_in_registered, PocketPose{point.x, point.y, 0.0});
    point = {moved.x, moved.y};
  }
  LineExtractionParams extraction;
  // 다리 안쪽 면은 입구 앞에서 비스듬히 보여 벽보다 짧다. 벽 길이는 wallHeading 이 따로 본다
  extraction.min_length = std::min(marker_wall_params_.min_length, marker_pocket_params_.min_leg_length);
  extraction.max_length = 3.0;
  const auto segments = extractLineSegments(points, extraction);
  wall = wallHeading(segments, marker_wall_params_);
  center = marker_pocket_center_ ? pocketCenter(segments, wall, marker_pocket_params_) : PocketCenter{};
  if (!wall.found) {
    if (quiet) {
      return false;
    }
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 3000, "Lift dock: no workstation wall in %zu scan points yet", points.size());
    return false;
  }
  if (quiet) {
    return true;
  }
  if (center.found) {
    RCLCPP_INFO(
      node_->get_logger(), "Lift dock: workstation legs inner faces %+.3f / %+.3f m (width %.3f m), centre %+.3f m from the registered axis",
      center.left, center.right, center.width, center.lateral);
  } else if (marker_pocket_center_) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 3000, "Lift dock: workstation legs not seen yet; keeping the marker position");
  }
  return true;
}

void TetraLiftDock::snapToPocketAxis(geometry_msgs::msg::PoseStamped & pose) const
{
  if (!pocket_center_locked_ || pose.header.frame_id != registered_yaw_frame_) {
    return;
  }
  const PocketPose dock{pose.pose.position.x, pose.pose.position.y, tf2::getYaw(pose.pose.orientation)};
  PocketPose along = composePose(invertPose(pocket_axis_fixed_), dock);
  along.y = 0.0;
  // 방향도 다리·벽으로 잰 축이다. 다리 사이에 가까워지면 마커가 영상보다 커져 방향이 20~30 도 틀어진 채 나왔다 (13:58 재시도)
  along.yaw = 0.0;
  const PocketPose snapped = composePose(pocket_axis_fixed_, along);
  pose.pose.position.x = snapped.x;
  pose.pose.position.y = snapped.y;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, snapped.yaw);
  pose.pose.orientation = tf2::toMsg(q);
}

}  // namespace tetra_docking
