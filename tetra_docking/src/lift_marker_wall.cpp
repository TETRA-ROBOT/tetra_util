// 마커 작업대 도킹의 축 방향을 뒤 벽으로 잰다 (TetraLiftDock, marker_use_registered_yaw + marker_wall_yaw, 계산 marker_wall.hpp)
//
// marker_use_registered_yaw 는 멀리서 7~9 도 흔들리는 마커 방향 대신 등록 작업대 방향을 쓰는데, 그 방향은 지도 값이라
// odom 으로 옮길 때 AMCL 방향 오차를 그대로 물려받는다 (실기 H 2026-12-22 13:15: 약 7 도, 로봇이 그 축대로 곧게 들어가 비뚤게 섰다).
// 그래서 도킹마다 서서 마커를 모으는 동안 pocket_scan_topic 에서 등록 자세 앞의 벽 선분을 찾아, 그 법선을 이번 도킹의 방향으로 쓴다.
// 벽을 못 찾으면 예전처럼 등록 방향이다. 앞으로 도킹하는 로봇만 (벽이 도킹을 마친 로봇 앞).
#include "tetra_docking/tetra_lift_dock.hpp"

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
  if (marker_wall_ && scan_topic_.empty()) {
    RCLCPP_WARN(node->get_logger(), "%s.marker_wall_yaw needs pocket_scan_topic; using the registered heading", name.c_str());
    marker_wall_ = false;
  }
}

// 이번 도킹의 등록 자세(frame)에서 벽 법선 방향을 잰다. 찾으면 yaw 에 넣고 true
bool TetraLiftDock::measureWallYaw(const std::string & frame, const PocketPose & registered, double & yaw)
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
  extraction.min_length = marker_wall_params_.min_length;
  extraction.max_length = 3.0;
  const auto wall = wallHeading(extractLineSegments(points, extraction), marker_wall_params_);
  if (!wall.found) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 3000, "Lift dock: no workstation wall in %zu scan points yet", points.size());
    return false;
  }
  yaw = angles::normalize_angle(registered.yaw + wall.offset);
  RCLCPP_INFO(
    node_->get_logger(),
    "Lift dock: workstation wall %.2f m long %.2f m ahead (rms %.4f m) turns the registered heading by %.1f deg; "
    "using the wall heading %.1f deg in %s",
    wall.length, wall.middle.x, wall.rms, angles::to_degrees(wall.offset), angles::to_degrees(yaw), frame.c_str());
  return true;
}

}  // namespace tetra_docking
