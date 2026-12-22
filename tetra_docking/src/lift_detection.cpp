// 작업대 도크(TetraLiftDock)가 도크를 찾는 방식 (detection_source)
//
// 충전 도크와 같은 값(tag | aruco | ar_track_alvar | lidar | lidar_line)·같은 판단(detection_source.hpp)을 쓰고,
// 관제가 작업대(LOAD·UNLOAD·WORKSTATION) 위치마다 목표 직전에 SetParameters 로 넣는다 (TetraSingleManagement dock-detection.ts).
// - 카메라 마커: <접두어><마커 번호> TF 자세를 도크 자세로 쓴다 (예전 태그 동작 그대로, ArUco·AR 태그는 tetra_dock_markers 중계 TF)
// - lidar: 이 도크에서는 ㄷ 자 포트 (lift_pocket.cpp, pocket_scan_topic). 충전 도크의 V 자 홈이 아니다
// - lidar_line: 충전 도크와 같은 LineDockTracker 로 판·벽면 직선 기준 자리. 놓치면 line_lost_timeout 동안 마지막 자세로 간다
// 그 인스턴스에 토픽이 없는 방식은 이유와 함께 거부한다. YAML 처음 값을 못 쓰면 태그로 뜬다.
#include "tetra_docking/tetra_lift_dock.hpp"

#include <cmath>
#include <limits>

#include "angles/angles.h"
#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
// getRefinedPose 사이가 이보다 길면 새 도킹 목표로 본다 (도킹 서버는 50 Hz 로 부른다)
constexpr double kNewSessionGap = 2.0;
}  // namespace

void TetraLiftDock::configureDetection(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  param_prefix_ = name + ".";
  detection_param_name_ = name + ".detection_source";
  auto declare = [&](const std::string & key, const rclcpp::ParameterValue & value) {
      nav2_util::declare_parameter_if_not_declared(node, param_prefix_ + key, value);
      return node->get_parameter(param_prefix_ + key);
    };
  const std::string initial = declare("detection_source", rclcpp::ParameterValue(std::string("tag"))).as_string();
  // 충전 도크(marker_sources.cpp)와 같은 이름·기본값. 비우면 그 마커로는 이 도크를 찾지 않는다
  marker_prefixes_[0] = marker_family_;
  marker_topics_[0] = declare("tag_detection_topic", rclcpp::ParameterValue(std::string("detections"))).as_string();
  marker_topics_[1] = declare("aruco_detection_topic", rclcpp::ParameterValue(std::string("/dock_markers/aruco/detections"))).as_string();
  marker_prefixes_[1] = declare("aruco_frame_prefix", rclcpp::ParameterValue(std::string("aruco:"))).as_string();
  marker_topics_[2] = declare("alvar_detection_topic", rclcpp::ParameterValue(std::string("/dock_markers/ar_track_alvar/detections"))).as_string();
  marker_prefixes_[2] = declare("alvar_frame_prefix", rclcpp::ParameterValue(std::string("alvar:"))).as_string();
  // 관제가 충전 도크와 같은 요청으로 넣는다. 이 도크는 마커 TF 를 그대로 쓰므로 크기는 쓰지 않는다
  declare("marker_size", rclcpp::ParameterValue(0.1));
  // 관제가 언도킹 직전에 켠다: 이 작업대 안에 서 있다 (lift_pocket_stand.cpp standingByRequest)
  declare("assume_docked", rclcpp::ParameterValue(false));
  // 켜면 마커 TF 를 충전 도크처럼 검출 자세로 보고 external_detection_*(마커면 → 도킹을 마친 base) 를 적용한다.
  // 끄면 예전처럼 마커 자세를 그대로 도크 자세로 쓴다 (M)
  tag_tf_as_detection_ = declare("tag_tf_as_detection", rclcpp::ParameterValue(false)).as_bool();
  line_lost_timeout_ = declare("line_lost_timeout", rclcpp::ParameterValue(1.0)).as_double();
  line_docking_threshold_ = declare("line_docking_threshold", rclcpp::ParameterValue(0.02)).as_double();

  for (std::size_t kind = 0; kind < kMarkerKinds; ++kind) {
    if (marker_topics_[kind].empty()) {
      continue;
    }
    marker_subs_[kind] = node->create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(
      marker_topics_[kind], 10,
      [this, kind](const apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr msg) {
        if (!msg->detections.empty()) {
          latest_marker_ids_[kind] = msg->detections[0].id;
        }
      });
  }
  line_tracker_.configure(node, name, tf2_buffer_);
  configureMarkerGuide(node, name);

  DetectionSource source = DetectionSource::kTag;
  const std::string reason = checkDetectionSourceValue(true, initial, detectionTopics(), source);
  if (!reason.empty()) {
    RCLCPP_ERROR(node->get_logger(), "%s: %s; using tags", detection_param_name_.c_str(), reason.c_str());
  }
  setDetectionSource(source);
  param_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onParameters(params); });
}

DetectionTopics TetraLiftDock::detectionTopics() const
{
  DetectionTopics topics;
  topics.lidar = scan_topic_;
  topics.lidar_param = "pocket_scan_topic";
  topics.line = line_tracker_.scanTopic();
  topics.markers = marker_topics_;
  return topics;
}

void TetraLiftDock::setDetectionSource(DetectionSource source)
{
  if (source != detection_source_.load()) {
    RCLCPP_INFO(node_->get_logger(), "%s -> %s", detection_param_name_.c_str(), detectionSourceName(source));
  }
  detection_source_ = source;
  setPocketActive(scanNeeded(source));
  line_tracker_.setActive(source == DetectionSource::kLidarLine);
}

rcl_interfaces::msg::SetParametersResult TetraLiftDock::onParameters(const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  std::optional<DetectionSource> next_source;
  std::optional<bool> next_assume;
  for (const auto & param : params) {
    if (param.get_name() == detection_param_name_) {
      const bool is_string = param.get_type() == rclcpp::ParameterType::PARAMETER_STRING;
      DetectionSource source = detectionSource();
      const std::string reason = checkDetectionSourceValue(
        is_string, is_string ? param.as_string() : std::string(), detectionTopics(), source);
      if (!reason.empty()) {
        result.successful = false;
        result.reason = reason;
        return result;
      }
      next_source = source;
    } else if (param.get_name() == param_prefix_ + "assume_docked") {
      if (param.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
        result.successful = false;
        result.reason = "assume_docked must be a bool";
        return result;
      }
      next_assume = param.as_bool();
    } else if (param.get_name() == param_prefix_ + "marker_size") {
      const bool numeric = param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ||
        param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
      if (!numeric) {
        result.successful = false;
        result.reason = "marker_size must be a number";
        return result;
      }
    }
  }
  const std::string reason = line_tracker_.applyParameters(params);
  if (!reason.empty()) {
    result.successful = false;
    result.reason = reason;
    return result;
  }
  if (next_source) {
    setDetectionSource(*next_source);
  }
  if (next_assume) {
    std::lock_guard<std::mutex> lock(assume_mutex_);
    assume_docked_ = *next_assume;
    assume_origin_valid_ = false;
    assume_set_at_ = std::chrono::steady_clock::now();
  }
  return result;
}

// 리프트 목표는 늘 마커 번호(dock id)로 온다. 비었을 때만 그 마커 종류의 마지막 검출 번호를 쓴다.
// marker_align 이면 먼저 입구 앞에서 서서 마커를 평균하고 축에 곧게 선 뒤 그 도크 자세를 고정한다 (alignToMarker).
// 아니면 마커가 가까워 믿지 않거나 안 보이면 전에 본 도크 자세로 가고(chooseMarkerDock), 양옆이 보이면 가운데로 옮긴다(centerMarkerDock)
bool TetraLiftDock::refineFromMarker(geometry_msgs::msg::PoseStamped & pose, const std::string & id)
{
  const rclcpp::Time now = node_->now();
  if (last_marker_refine_.nanoseconds() == 0 || (now - last_marker_refine_).seconds() > kNewSessionGap) {
    resetMarkerAlign(marker_retry_);
    marker_retry_ = false;
  }
  last_marker_refine_ = now;
  geometry_msgs::msg::PoseStamped detected = pose;
  double marker_distance = std::numeric_limits<double>::quiet_NaN();
  rclcpp::Time marker_stamp{0, 0, RCL_ROS_TIME};
  const bool seen = lookupMarkerDock(detected, id, marker_distance, marker_stamp);
  // 마커 TF 는 마지막 검출에 멈춰 있어도 버퍼에 남는다. 새 검출만 평균에 넣는다
  const bool fresh = seen && marker_stamp != last_marker_stamp_;
  if (fresh) {
    last_marker_stamp_ = marker_stamp;
  }
  if (alignToMarker(detected, seen, fresh, marker_distance, now)) {
    return false;
  }
  if (marker_locked_) {
    // 들어가는 동안 스캔마다 벽·다리로 따라 옮긴다: odom 방향이 실제 회전을 놓쳐도 작업대에 맞춰 들어간다
    followWorkstationAxis(AxisFollowParams{}, "entering");
    pose = marker_dock_;
    pose.header.stamp = now;
  } else if (!chooseMarkerDock(pose, detected, seen, marker_distance)) {
    return false;
  }
  centerMarkerDock(pose);
  // isDocked(SimpleNonChargingDock)는 dock_pose_ 로 도착을 본다. 예전에는 넣지 않아 마커 모드에서 도착 판정이 되지 않았다
  dock_pose_ = pose;
  return true;
}

// 마커 TF 로 도크 자세를 구한다. marker_distance 는 지금 로봇(base)과 마커 사이 평면 거리 (모르면 NaN), marker_stamp 는 검출 시각
bool TetraLiftDock::lookupMarkerDock(
  geometry_msgs::msg::PoseStamped & pose, const std::string & id, double & marker_distance, rclcpp::Time & marker_stamp)
{
  const DetectionSource source = detectionSource();
  std::string marker_id = id;
  const int latest = latest_marker_ids_[markerIndex(source)].load();
  if (marker_id.empty() && latest >= 0) {
    marker_id = std::to_string(latest);
  }
  const std::string target_frame = markerFrame(marker_prefixes_, source, marker_id);
  if (target_frame.empty() || !tf2_buffer_->canTransform(pose.header.frame_id, target_frame, tf2::TimePointZero)) {
    return false;
  }
  try {
    auto tf = tf2_buffer_->lookupTransform(pose.header.frame_id, target_frame, tf2::TimePointZero);
    pose.header.stamp = tf.header.stamp;
    marker_stamp = rclcpp::Time(tf.header.stamp, RCL_ROS_TIME);
    pose.pose.position.x = tf.transform.translation.x;
    pose.pose.position.y = tf.transform.translation.y;
    pose.pose.position.z = tf.transform.translation.z;
    pose.pose.orientation = tf.transform.rotation;
    // 마커 TF 는 마지막 검출 시각에 멈춰 있어도 버퍼에 남는다. 거리는 지금 로봇 자리에서 잰다
    PocketPose robot;
    if (lookupPose2d(pose.header.frame_id, base_frame_id_, robot)) {
      marker_distance = std::hypot(tf.transform.translation.x - robot.x, tf.transform.translation.y - robot.y);
    }
    if (tag_tf_as_detection_) {
      std::optional<double> registered_yaw;
      double yaw = 0.0;
      if (marker_registered_yaw_ && registeredYawIn(pose.header.frame_id, yaw)) {
        registered_yaw = yaw;
      }
      // 뒤 벽·다리로 축을 잰 뒤에는 마커 방향이 아무리 달라도 축을 쓴다: AR 태그 방향은 20~30 도 튀어(자세 모호성)
      // 0.62 m 이동량을 그 방향으로 더하면 도크 자세가 5 cm 얕아져 범퍼가 닿기 전에 실패했다 (실기 H 2026-12-22 15:3x)
      applyExternalDetection(pose, registered_yaw, wall_yaw_locked_ || pocket_center_locked_);
      snapToPocketAxis(pose);
    }
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "TF lookup failed for marker %s: %s", target_frame.c_str(), ex.what());
    return false;
  }
}

// SimpleNonChargingDock 이 detected_dock_pose 토픽에 하는 것과 같다: 회전을 돌려 yaw 만 남기고, 그 방향으로 이동량을 더한다.
// yaw_override 가 있으면(등록 작업대 방향) 마커 방향 대신 그 방향으로 이동량을 더한다: 멀리서 본 마커 방향은 한 장마다 7~9 도 흔들려
// 0.62 m 이동량이 옆 10 cm 가까이 흔들렸다 (실기 H 2026-12-22). 마커와 등록 방향이 max_diff 넘게 다르면 마커가 다른 것이라 보고 마커 방향을 쓴다
void TetraLiftDock::applyExternalDetection(
  geometry_msgs::msg::PoseStamped & pose, std::optional<double> yaw_override, bool measured_axis) const
{
  tf2::Quaternion marker;
  tf2::fromMsg(pose.pose.orientation, marker);
  double yaw = tf2::getYaw(marker * external_detection_rotation_);
  if (yaw_override) {
    const double diff = angles::shortest_angular_distance(*yaw_override, yaw);
    if (measured_axis || std::abs(diff) <= marker_registered_yaw_max_diff_) {
      if (measured_axis && std::abs(diff) > marker_registered_yaw_max_diff_) {
        RCLCPP_INFO_THROTTLE(
          node_->get_logger(), *node_->get_clock(), 5000,
          "Lift dock: marker heading %.1f deg off the measured workstation axis; using the axis", angles::to_degrees(diff));
      }
      yaw = *yaw_override;
    } else {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000,
        "Lift dock: marker heading %.1f deg from the registered workstation heading (limit %.1f); using the marker heading",
        angles::to_degrees(diff), angles::to_degrees(marker_registered_yaw_max_diff_));
    }
  }
  const PocketPose dock = applyMarkerOffset(dockFromMarker(
    pose.pose.position.x, pose.pose.position.y, yaw, external_detection_translation_x_, external_detection_translation_y_));
  tf2::Quaternion flat;
  flat.setRPY(0.0, 0.0, dock.yaw);
  pose.pose.orientation = tf2::toMsg(flat);
  pose.pose.position.x = dock.x;
  pose.pose.position.y = dock.y;
  pose.pose.position.z = 0.0;
}

// 직선 판 기준 자리로 가는 한 주기. 처음 기준은 지도에 등록한 작업대 위치(pose), 이후는 지난 검출
bool TetraLiftDock::refineFromLine(geometry_msgs::msg::PoseStamped & pose)
{
  const rclcpp::Time now = node_->now();
  if (last_line_refine_.nanoseconds() == 0 || (now - last_line_refine_).seconds() > kNewSessionGap) {
    line_tracker_.resetSession();
    line_last_ = geometry_msgs::msg::PoseStamped();
  }
  last_line_refine_ = now;
  geometry_msgs::msg::PoseStamped detected = pose;
  if (line_tracker_.track(detected, std::max(0.5, external_detection_timeout_))) {
    pose = detected;
    line_last_ = detected;
    line_seen_ = now;
  } else if (!line_last_.header.frame_id.empty() && line_last_.header.frame_id == pose.header.frame_id &&
    (now - line_seen_).seconds() <= line_lost_timeout_)
  {
    // 판 끝이 가려지거나 최소 거리 안으로 들어와 한두 장 못 찾는 것은 마지막 자세로 이어 간다
    pose = line_last_;
    pose.header.stamp = now;
  } else {
    return false;
  }
  dock_pose_ = pose;
  dock_pose_pub_->publish(pose);
  return true;
}

// 직선 기준 자리는 계산한 도크 자세라 좁은 폭으로 도착을 본다 (태그 모드의 docking_threshold 는 마커 자세 기준이라 넓다)
bool TetraLiftDock::isDockedAtLine()
{
  if (dock_pose_.header.frame_id.empty() || (node_->now() - last_line_refine_).seconds() > kNewSessionGap) {
    return false;
  }
  PocketPose robot;
  if (!lookupPose2d(dock_pose_.header.frame_id, base_frame_id_, robot)) {
    return false;
  }
  const bool docked = std::hypot(robot.x - dock_pose_.pose.position.x, robot.y - dock_pose_.pose.position.y) <= line_docking_threshold_;
  if (docked && (node_->now() - last_line_refine_).seconds() <= 1.0) {
    stop_pub_->publish(geometry_msgs::msg::Twist());
  }
  return docked;
}

}  // namespace tetra_docking
