// 라이다 직선 도킹 (detection_source: lidar_line, 관제 옵션 dock_detection 또는 도킹 위치별 설정)
//
// 카메라 마커 없이 2D 스캔에서 도킹 판·벽면 같은 곧은 선분(길이 line_min_length~line_max_length)을 찾고,
// 그 선분 기준으로 관제가 도킹 위치마다 정한 거리·좌우·각도 오프셋(line_dock_distance/_lateral/_yaw)을 도크 자세로 쓴다.
// 계산은 line_dock.cpp (순수, test/test_line_dock.cpp). 여러 선분이 보이면 그 도크 자세가 지난 검출(처음에는 등록된 도킹 위치)에
// 가장 가까운 것을 고른다. 그래서 등록된 도킹 위치가 실제 자리에서 line_match_distance 안이어야 한다.
//
// 스캔은 이 모드일 때만 구독하고, 계산은 도킹 중 getRefinedPose 에서만 한다 (평소에는 CPU 를 쓰지 않는다).
// 검출 자세는 이미 도크 자세라 external_detection_*(태그면 → 도크) 를 거치지 않는다. 영점·blind approach·마지막 구간 보정은 태그와 같다.
// 태그 staging·탐색·확인은 건너뛰고 등록된 도크 자세 + staging_x_offset 에서 시작한다 (V 자 홈과 같다).
#include "tetra_docking/tetra_charging_dock.hpp"

#include <chrono>
#include <cmath>
#include <thread>

#include "nav2_util/node_utils.hpp"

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

void TetraChargingDock::configureLineDetection(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  line_node_ = node;
  line_param_prefix_ = name + ".";
  auto param = [&](const std::string & key, const rclcpp::ParameterValue & value) {
      nav2_util::declare_parameter_if_not_declared(node, line_param_prefix_ + key, value);
      return node->get_parameter(line_param_prefix_ + key);
    };
  // 비우면 이 인스턴스는 직선 도킹을 쓸 수 없다
  line_scan_topic_ = param("line_scan_topic", rclcpp::ParameterValue(std::string(""))).as_string();
  LineSettings settings;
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
  {
    std::lock_guard<std::mutex> lock(line_mutex_);
    line_settings_ = settings;
  }
  line_param_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onLineParameters(params); });

  // 모든 방식의 토픽을 안 뒤에 YAML 의 처음 방식을 정한다. 이 인스턴스가 쓸 수 없는 방식이면 태그로 둔다
  const auto source = parseDetectionSource(node->get_parameter(lidar_param_name_).as_string());
  const bool usable = source && detectionSourceUnavailable(*source).empty();
  setDetectionSource(usable ? *source : DetectionSource::kTag);
  RCLCPP_INFO(
    node->get_logger(), "%s: detection_source=%s, line_scan_topic='%s', line %.2f~%.2f m",
    name.c_str(), detectionSourceName(detectionSource()), line_scan_topic_.c_str(),
    settings.extraction.min_length, settings.extraction.max_length);
}

rcl_interfaces::msg::SetParametersResult TetraChargingDock::onLineParameters(const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::lock_guard<std::mutex> lock(line_mutex_);
  LineSettings next = line_settings_;
  double next_marker_size = marker_size_.load();
  for (const auto & param : params) {
    const std::string & full = param.get_name();
    if (full.rfind(line_param_prefix_, 0) != 0) {
      continue;
    }
    const std::string key = full.substr(line_param_prefix_.size());
    const bool numeric = param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
      param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
    const double value = param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ? param.as_double() :
      (numeric ? static_cast<double>(param.as_int()) : 0.0);
    if (key == "line_dock_distance" || key == "line_dock_lateral" || key == "line_dock_yaw" ||
      key == "line_min_length" || key == "line_max_length" || key == "marker_size")
    {
      if (!numeric || !std::isfinite(value)) {
        result.successful = false;
        result.reason = key + " must be a number";
        return result;
      }
    }
    if (key == "line_dock_distance") {
      next.offset.distance = value;
    } else if (key == "line_dock_lateral") {
      next.offset.lateral = value;
    } else if (key == "line_dock_yaw") {
      next.offset.yaw = value;
    } else if (key == "line_min_length") {
      next.extraction.min_length = std::max(0.05, value);
    } else if (key == "line_max_length") {
      next.extraction.max_length = std::max(0.05, value);
    } else if (key == "marker_size") {
      // ArUco·AR 태그 한 변(m). 관제가 도킹 목표마다 넣는다 (AprilTag 는 tag_size 그대로)
      if (value <= 0.0) {
        result.successful = false;
        result.reason = "marker_size must be positive";
        return result;
      }
      next_marker_size = value;
    }
  }
  line_settings_ = next;
  marker_size_ = next_marker_size;
  return result;
}

void TetraChargingDock::updateLineScanSubscription(bool line_mode)
{
  if (!line_mode || line_scan_topic_.empty()) {
    line_scan_sub_.reset();
    std::lock_guard<std::mutex> lock(line_mutex_);
    latest_line_scan_.reset();
    return;
  }
  if (line_scan_sub_) {
    return;
  }
  auto node = line_node_.lock();
  if (!node) {
    return;
  }
  line_scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
    line_scan_topic_, rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { lineScanCallback(msg); });
}

// 받기만 한다. 선분 찾기는 도킹 중 getRefinedPose 에서 한다
void TetraChargingDock::lineScanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(line_mutex_);
  latest_line_scan_ = msg;
}

void TetraChargingDock::resetLineSession()
{
  std::lock_guard<std::mutex> lock(line_mutex_);
  line_filtered_ = geometry_msgs::msg::PoseStamped();
}

bool TetraChargingDock::detectLineDock(
  const geometry_msgs::msg::PoseStamped & reference, double max_distance, double max_yaw,
  geometry_msgs::msg::PoseStamped & dock)
{
  sensor_msgs::msg::LaserScan::SharedPtr scan;
  LineSettings settings;
  {
    std::lock_guard<std::mutex> lock(line_mutex_);
    scan = latest_line_scan_;
    settings = line_settings_;
  }
  if (!scan) {
    return false;
  }
  const rclcpp::Time stamp(scan->header.stamp, RCL_ROS_TIME);
  if (node_->now() - stamp > rclcpp::Duration::from_seconds(std::max(0.5, external_detection_timeout_))) {
    return false;
  }
  geometry_msgs::msg::TransformStamped frame_from_scan;
  try {
    frame_from_scan = tf2_buffer_->lookupTransform(
      reference.header.frame_id, scan->header.frame_id, tf2_ros::fromRclcpp(stamp), tf2::durationFromSec(0.1));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "Line dock scan TF failed: %s", ex.what());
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
      node_->get_logger(), *node_->get_clock(), 2000,
      "Line dock: %zu line(s) of %.2f~%.2f m, none within %.2f m of the expected dock pose",
      candidates.size(), settings.extraction.min_length, settings.extraction.max_length, max_distance);
    return false;
  }
  dock.header.frame_id = reference.header.frame_id;
  dock.header.stamp = scan->header.stamp;
  writePlanar(candidates[static_cast<std::size_t>(best)], dock.pose);
  return true;
}

// 직선 검출로 도크 자세를 구하는 한 주기. 놓쳤으면 도크 바로 앞에서만 마지막 자세로 마저 간다 (태그와 같은 blind approach)
bool TetraChargingDock::refineFromLineDetection(geometry_msgs::msg::PoseStamped & pose, const std::string & /*id*/)
{
  geometry_msgs::msg::PoseStamped reference = pose;
  double filter_coef = 1.0;
  double match_distance = 0.5;
  double match_yaw = 0.6;
  {
    std::lock_guard<std::mutex> lock(line_mutex_);
    match_distance = line_settings_.match_distance;
    match_yaw = line_settings_.match_yaw;
    if (line_filtered_.header.frame_id == pose.header.frame_id) {
      reference = line_filtered_;
      filter_coef = line_settings_.filter_coef;
    }
  }
  geometry_msgs::msg::PoseStamped detected;
  if (!detectLineDock(reference, match_distance, match_yaw, detected)) {
    if (getBlindApproachPose(pose)) {
      shapeFinalApproach(pose);
      return true;
    }
    return false;
  }
  // 처음 검출은 그대로, 그다음부터는 지난 값과 섞는다 (reference 가 지난 평활 값)
  const PlanarPose blended = blendPose(planarFromPose(reference.pose), planarFromPose(detected.pose), filter_coef);
  writePlanar(blended, detected.pose);
  {
    std::lock_guard<std::mutex> lock(line_mutex_);
    line_filtered_ = detected;
  }
  pose = detected;
  applyDockOffset(pose);
  dock_pose_ = pose;
  dock_pose_pub_->publish(pose);
  last_detected_dock_pose_ = pose;
  last_detection_time_ = node_->now();
  shapeFinalApproach(pose);
  return true;
}

// 언도킹 전용 인스턴스: 지금 스캔으로 구한 도크 자세가 로봇 자리(base_link 원점) 가까이면 도크에 붙어 있다
bool TetraChargingDock::isLineDockAhead()
{
  geometry_msgs::msg::PoseStamped robot;
  robot.header.frame_id = base_frame_id_;
  robot.pose.orientation.w = 1.0;
  double tolerance = 0.2;
  bool have_scan = false;
  {
    std::lock_guard<std::mutex> lock(line_mutex_);
    tolerance = line_settings_.undock_tolerance;
    have_scan = static_cast<bool>(latest_line_scan_);
  }
  // 관제가 언도킹 직전에 이 모드로 바꾸면 스캔 구독이 막 생겨 아직 받은 스캔이 없다. 스캔 한두 장(약 0.1~0.2 s)만큼 기다린다
  for (int waited = 0; !have_scan && waited < 10 && rclcpp::ok(); ++waited) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::lock_guard<std::mutex> lock(line_mutex_);
    have_scan = static_cast<bool>(latest_line_scan_);
  }
  geometry_msgs::msg::PoseStamped dock;
  return detectLineDock(robot, tolerance, kUndockMaxYaw, dock);
}

}  // namespace tetra_docking
