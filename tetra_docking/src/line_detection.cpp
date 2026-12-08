// 라이다 직선 도킹 (detection_source: lidar_line, 관제 옵션 dock_detection 또는 도킹 위치별 설정) — 충전 도크 쪽
//
// 스캔 구독·선분 찾기·평활은 작업대 도크(TetraLiftDock)와 같은 LineDockTracker(line_dock_tracker.cpp)가 한다.
// 등록된 도킹 위치가 실제 자리에서 line_match_distance 안이어야 한다 (그 근처 선분만 고른다).
// 검출 자세는 이미 도크 자세라 external_detection_*(태그면 → 도크) 를 거치지 않는다. 영점·blind approach·마지막 구간 보정은 태그와 같다.
// 태그 staging·탐색·확인은 건너뛰고 등록된 도크 자세 + staging_x_offset 에서 시작한다 (V 자 홈과 같다).
#include "tetra_docking/tetra_charging_dock.hpp"

#include <cmath>

namespace tetra_docking
{

void TetraChargingDock::configureLineDetection(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  line_tracker_.configure(node, name, tf2_buffer_);
  line_param_prefix_ = name + ".";
  line_param_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onLineParameters(params); });

  // 모든 방식의 토픽을 안 뒤에 YAML 의 처음 방식을 정한다. 이 인스턴스가 쓸 수 없는 방식이면 태그로 둔다
  const auto source = parseDetectionSource(node->get_parameter(lidar_param_name_).as_string());
  const bool usable = source && detectionSourceUnavailable(*source).empty();
  setDetectionSource(usable ? *source : DetectionSource::kTag);
  RCLCPP_INFO(
    node->get_logger(), "%s: detection_source=%s, line_scan_topic='%s'",
    name.c_str(), detectionSourceName(detectionSource()), line_tracker_.scanTopic().c_str());
}

rcl_interfaces::msg::SetParametersResult TetraChargingDock::onLineParameters(const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  // ArUco·AR 태그 한 변(m). 관제가 도킹 목표마다 넣는다 (AprilTag 는 tag_size 그대로). 직선 값보다 먼저 검사해 한 번에 바꾼다
  double next_marker_size = marker_size_.load();
  for (const auto & param : params) {
    if (param.get_name() != line_param_prefix_ + "marker_size") {
      continue;
    }
    const bool is_double = param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE;
    const bool is_int = param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER;
    const double value = is_double ? param.as_double() : (is_int ? static_cast<double>(param.as_int()) : NAN);
    if (!std::isfinite(value) || value <= 0.0) {
      result.successful = false;
      result.reason = "marker_size must be a positive number";
      return result;
    }
    next_marker_size = value;
  }
  const std::string reason = line_tracker_.applyParameters(params);
  if (!reason.empty()) {
    result.successful = false;
    result.reason = reason;
    return result;
  }
  marker_size_ = next_marker_size;
  return result;
}

// 직선 검출로 도크 자세를 구하는 한 주기. 놓쳤으면 도크 바로 앞에서만 마지막 자세로 마저 간다 (태그와 같은 blind approach)
bool TetraChargingDock::refineFromLineDetection(geometry_msgs::msg::PoseStamped & pose, const std::string & /*id*/)
{
  geometry_msgs::msg::PoseStamped detected = pose;
  if (!line_tracker_.track(detected, external_detection_timeout_)) {
    if (getBlindApproachPose(pose)) {
      shapeFinalApproach(pose);
      return true;
    }
    return false;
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
  return line_tracker_.dockAhead(base_frame_id_, external_detection_timeout_);
}

}  // namespace tetra_docking
