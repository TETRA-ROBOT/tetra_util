// 라이다 직선 도킹의 스캔·파라미터·선분 찾기 (충전 도크와 작업대 도크가 같이 쓴다, line_dock_tracker.hpp)
//
// 2D 스캔에서 도킹 판·벽면 같은 곧은 선분(길이 line_min_length~line_max_length)을 찾고,
// 그 선분 기준으로 관제가 도킹 위치마다 정한 거리·좌우·각도 오프셋(line_dock_distance/_lateral/_yaw)을 도크 자세로 쓴다.
// 여러 선분이 보이면 그 도크 자세가 지난 검출(처음에는 등록된 도킹 위치)에 가장 가까운 것을 고른다.
// 스캔은 직선 모드일 때만 구독하고, 계산은 도킹 중 getRefinedPose 에서만 한다.
#include "tetra_docking/line_dock_tracker.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer_interface.h"

namespace tetra_docking
{

namespace
{
// 언도킹 판단: 지금 스캔으로 구한 도크 자세가 로봇 방향에서 이 안이면 붙은 것으로 본다
constexpr double kUndockMaxYaw = 0.35;

PlanarPose planarFromPose(const geometry_msgs::msg::Pose & pose)
{
  return {pose.position.x, pose.position.y, tf2::getYaw(pose.orientation)};
}

void writePlanar(const PlanarPose & planar, geometry_msgs::msg::Pose & pose)
{
  pose.position.x = planar.x;
  pose.position.y = planar.y;
  pose.position.z = 0.0;
  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, planar.yaw);
  pose.orientation = tf2::toMsg(orientation);
}
}  // namespace

void LineDockTracker::configure(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
  std::shared_ptr<tf2_ros::Buffer> tf)
{
  node_ = node;
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  tf_ = tf;
  prefix_ = name + ".";
  auto param = [&](const std::string & key, const rclcpp::ParameterValue & value) {
      nav2_util::declare_parameter_if_not_declared(node, prefix_ + key, value);
      return node->get_parameter(prefix_ + key);
    };
  scan_topic_ = param("line_scan_topic", rclcpp::ParameterValue(std::string(""))).as_string();
  Settings settings;
  settings.extraction.min_length = param("line_min_length", rclcpp::ParameterValue(0.3)).as_double();
  settings.extraction.max_length = param("line_max_length", rclcpp::ParameterValue(1.2)).as_double();
  settings.extraction.max_gap = param("line_max_gap", rclcpp::ParameterValue(0.08)).as_double();
  settings.extraction.split_distance = param("line_split_distance", rclcpp::ParameterValue(0.02)).as_double();
  settings.extraction.min_points = static_cast<std::size_t>(param("line_min_points", rclcpp::ParameterValue(8)).as_int());
  settings.extraction.max_rms = param("line_max_rms", rclcpp::ParameterValue(0.015)).as_double();
  settings.max_range = param("line_max_range", rclcpp::ParameterValue(3.0)).as_double();
  settings.match_distance = param("line_match_distance", rclcpp::ParameterValue(0.5)).as_double();
  settings.match_yaw = param("line_match_yaw", rclcpp::ParameterValue(0.6)).as_double();
  settings.filter_coef = param("line_filter_coef", rclcpp::ParameterValue(0.3)).as_double();
  settings.undock_tolerance = param("line_undock_tolerance", rclcpp::ParameterValue(0.2)).as_double();
  // 도킹 위치마다 다르다: 관제가 목표 직전에 넣는다 (TetraSingleManagement dock-detection.ts)
  settings.offset.distance = param("line_dock_distance", rclcpp::ParameterValue(0.5)).as_double();
  settings.offset.lateral = param("line_dock_lateral", rclcpp::ParameterValue(0.0)).as_double();
  settings.offset.yaw = param("line_dock_yaw", rclcpp::ParameterValue(0.0)).as_double();
  // 후진 도킹(M)은 로봇이 판을 등진다. 도킹 서버의 dock_backwards 를 따른다
  bool backwards = false;
  if (node->has_parameter("dock_backwards")) {
    node->get_parameter("dock_backwards", backwards);
  }
  settings.offset.backwards = backwards;
  std::lock_guard<std::mutex> lock(mutex_);
  settings_ = settings;
}

std::string LineDockTracker::applyParameters(const std::vector<rclcpp::Parameter> & params)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Settings next = settings_;
  for (const auto & param : params) {
    const std::string & full = param.get_name();
    if (full.rfind(prefix_, 0) != 0) {
      continue;
    }
    const std::string key = full.substr(prefix_.size());
    if (key != "line_dock_distance" && key != "line_dock_lateral" && key != "line_dock_yaw" &&
      key != "line_min_length" && key != "line_max_length")
    {
      continue;
    }
    const bool is_double = param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE;
    const bool is_int = param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
    const double value = is_double ? param.as_double() : (is_int ? static_cast<double>(param.as_int()) : NAN);
    if (!std::isfinite(value)) {
      return key + " must be a number";
    }
    if (key == "line_dock_distance") {
      next.offset.distance = value;
    } else if (key == "line_dock_lateral") {
      next.offset.lateral = value;
    } else if (key == "line_dock_yaw") {
      next.offset.yaw = value;
    } else if (key == "line_min_length") {
      next.extraction.min_length = std::max(0.05, value);
    } else {
      next.extraction.max_length = std::max(0.05, value);
    }
  }
  settings_ = next;
  return std::string();
}

void LineDockTracker::setActive(bool active)
{
  if (!active || scan_topic_.empty()) {
    scan_sub_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    latest_scan_.reset();
    return;
  }
  if (scan_sub_) {
    return;
  }
  auto node = node_.lock();
  if (!node) {
    return;
  }
  scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { scanCallback(msg); });
}

// 받기만 한다. 선분 찾기는 도킹 중 getRefinedPose 에서 한다
void LineDockTracker::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  latest_scan_ = msg;
}

void LineDockTracker::resetSession()
{
  std::lock_guard<std::mutex> lock(mutex_);
  filtered_ = geometry_msgs::msg::PoseStamped();
}

bool LineDockTracker::detect(
  const geometry_msgs::msg::PoseStamped & reference, double max_distance, double max_yaw, double max_age,
  geometry_msgs::msg::PoseStamped & dock)
{
  sensor_msgs::msg::LaserScan::SharedPtr scan;
  Settings settings;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = latest_scan_;
    settings = settings_;
  }
  if (!scan || !clock_) {
    return false;
  }
  const rclcpp::Time stamp(scan->header.stamp, RCL_ROS_TIME);
  if (clock_->now() - stamp > rclcpp::Duration::from_seconds(std::max(0.5, max_age))) {
    return false;
  }
  geometry_msgs::msg::TransformStamped frame_from_scan;
  try {
    frame_from_scan = tf_->lookupTransform(
      reference.header.frame_id, scan->header.frame_id, tf2_ros::fromRclcpp(stamp), tf2::durationFromSec(0.1));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "Line dock scan TF failed: %s", ex.what());
    return false;
  }
  tf2::Transform transform;
  tf2::fromMsg(frame_from_scan.transform, transform);
  std::vector<Point2> points;
  points.reserve(scan->ranges.size());
  const double max_range = std::min(static_cast<double>(scan->range_max), settings.max_range);
  for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
    const double range = scan->ranges[i];
    if (!std::isfinite(range) || range < scan->range_min || range > max_range) {
      continue;
    }
    const double angle = scan->angle_min + static_cast<double>(i) * scan->angle_increment;
    const tf2::Vector3 point = transform * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0.0);
    points.push_back({point.x(), point.y()});
  }
  const tf2::Vector3 origin = transform.getOrigin();
  std::vector<PlanarPose> candidates;
  for (const auto & segment : extractLineSegments(points, settings.extraction)) {
    candidates.push_back(dockPoseFromLine(segment, {origin.x(), origin.y()}, settings.offset));
  }
  const int best = closestLineDock(candidates, planarFromPose(reference.pose), max_distance, max_yaw);
  if (best < 0) {
    RCLCPP_INFO_THROTTLE(
      logger_, *clock_, 2000,
      "Line dock: %zu line(s) of %.2f~%.2f m, none within %.2f m of the expected dock pose",
      candidates.size(), settings.extraction.min_length, settings.extraction.max_length, max_distance);
    return false;
  }
  dock.header.frame_id = reference.header.frame_id;
  dock.header.stamp = scan->header.stamp;
  writePlanar(candidates[static_cast<std::size_t>(best)], dock.pose);
  return true;
}

bool LineDockTracker::track(geometry_msgs::msg::PoseStamped & pose, double max_age)
{
  geometry_msgs::msg::PoseStamped reference = pose;
  double filter_coef = 1.0;
  double match_distance = 0.5;
  double match_yaw = 0.6;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    match_distance = settings_.match_distance;
    match_yaw = settings_.match_yaw;
    if (filtered_.header.frame_id == pose.header.frame_id) {
      reference = filtered_;
      filter_coef = settings_.filter_coef;
    }
  }
  geometry_msgs::msg::PoseStamped detected;
  if (!detect(reference, match_distance, match_yaw, max_age, detected)) {
    return false;
  }
  // 처음 검출은 그대로, 그다음부터는 지난 값과 섞는다 (reference 가 지난 평활 값). 선분 끝점이 스캔마다 1~2 cm 흔들린다
  const PlanarPose blended = blendPose(planarFromPose(reference.pose), planarFromPose(detected.pose), filter_coef);
  writePlanar(blended, detected.pose);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    filtered_ = detected;
  }
  pose = detected;
  return true;
}

bool LineDockTracker::dockAhead(const std::string & base_frame, double max_age)
{
  geometry_msgs::msg::PoseStamped robot;
  robot.header.frame_id = base_frame;
  robot.pose.orientation.w = 1.0;
  double tolerance = 0.2;
  bool have_scan = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    tolerance = settings_.undock_tolerance;
    have_scan = static_cast<bool>(latest_scan_);
  }
  // 관제가 언도킹 직전에 이 모드로 바꾸면 스캔 구독이 막 생겨 아직 받은 스캔이 없다. 스캔 한두 장(약 0.1~0.2 s)만큼 기다린다
  for (int waited = 0; !have_scan && waited < 10 && rclcpp::ok(); ++waited) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::lock_guard<std::mutex> lock(mutex_);
    have_scan = static_cast<bool>(latest_scan_);
  }
  geometry_msgs::msg::PoseStamped dock;
  return detect(robot, tolerance, kUndockMaxYaw, max_age, dock);
}

}  // namespace tetra_docking
