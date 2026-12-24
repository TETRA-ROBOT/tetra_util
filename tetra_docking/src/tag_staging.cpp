// 태그 정렬 staging: 도킹을 시작할 때 태그가 보이면 그 검출로 도크 자세를 다시 구해 태그 정면 축 위의
// staging 자세를 돌려준다. tag_staging_direct 면 플러그인이 odom 으로 직접 몰고(direct_staging.cpp), 아니면 도킹 서버가
// 이 자세로 Nav2(NavigateToPose)를 보낸다. 거기서 마지막 직선 접근을 한다.
// 비스듬한 자리에서 바로 접근하면 제어 법칙이 도는 동안 태그가 시야 밖으로 나가 검출 실패(904)로 멈췄다
// (SM 은 RGB 센서가 중심에서 옆으로 치우쳐 더 일찍 놓쳤다).
#include "tetra_docking/tetra_charging_dock.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "tetra_docking/backward_projection.hpp"
#include "angles/angles.h"
#include "tetra_docking/tag_search_plan.hpp"
#include "tetra_docking/undock_extension.hpp"

#include <cmath>
#include <algorithm>

namespace tetra_docking
{

void TetraChargingDock::configureTagStaging(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  // 선언과 읽기를 한 번에 한다 (기본값은 생성자 값과 같다)
  auto param = [&](const std::string & key, const rclcpp::ParameterValue & value, auto & target) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, value);
      node->get_parameter(name + "." + key, target);
    };
  // 꺼 두면 staging 은 목표 도크 자세 + staging_x_offset 그대로다 (M, 언도킹 전용 인스턴스)
  param("tag_staging", rclcpp::ParameterValue(false), tag_staging_);
  // 도크 자세(접점 위치의 base_link)에서 staging 까지 거리. 카메라 정보가 있으면 태그가 영상에 다 들어오도록 조정한다
  param("tag_staging_distance", rclcpp::ParameterValue(0.6), tag_staging_distance_);
  param("tag_staging_distance_min", rclcpp::ParameterValue(0.4), tag_staging_distance_min_);
  param("tag_staging_distance_max", rclcpp::ParameterValue(1.0), tag_staging_distance_max_);
  // 검출 자세는 프레임마다 수 cm, 수 도씩 흔들린다. 이 시간 동안 모아 평균한다
  param("tag_staging_sample_time", rclcpp::ParameterValue(0.6), tag_staging_sample_time_);
  param("tag_staging_min_samples", rclcpp::ParameterValue(3), tag_staging_min_samples_);
  param("tag_staging_max_age", rclcpp::ParameterValue(1.5), tag_staging_max_age_);
  // 멀거나 비스듬한 태그는 yaw 추정이 크게 틀려 staging 이 축에서 벗어난다
  param("tag_staging_max_tag_distance", rclcpp::ParameterValue(2.5), tag_staging_max_tag_distance_);
  param("tag_staging_max_oblique", rclcpp::ParameterValue(0.87), tag_staging_max_oblique_);
  // 이미 도크 축 위에서 도크를 보고 있으면 (staging 보다 가까워도) Nav2 로 물러나지 않고 바로 접근한다
  param("tag_staging_skip_lateral", rclcpp::ParameterValue(0.05), tag_staging_skip_lateral_);
  param("tag_staging_skip_yaw", rclcpp::ParameterValue(0.1), tag_staging_skip_yaw_);
  param("tag_size", rclcpp::ParameterValue(0.1), tag_size_);
  param("tag_min_pixels", rclcpp::ParameterValue(50.0), tag_min_pixels_);
  param("tag_image_margin", rclcpp::ParameterValue(10.0), tag_image_margin_);
  param("camera_info_topic", rclcpp::ParameterValue(std::string("")), camera_info_topic_);
  // 비우면 도크 프레임(map)에서 staging 을 낸다. map 은 AMCL 이 로봇이 움직일 때마다 보정해, 태그를 본 뒤 첫 주행에서
  // map->odom 이 바뀌면 staging 이 실제 태그 축에서 벗어난다 (실기 M 2026-11-10: Nav2 는 도착인데 태그가 14도 옆).
  // odom 으로 내면 Nav2 가 재계획마다 최신 TF 로 목표를 옮겨 실제 태그 기준으로 선다
  param("tag_staging_frame", rclcpp::ParameterValue(std::string("")), tag_staging_frame_);

  if (tag_staging_ && !camera_info_topic_.empty()) {
    camera_info_sub_ = node->create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TetraChargingDock::cameraInfoCallback, this, std::placeholders::_1));
  }
}

void TetraChargingDock::cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(intrinsics_mutex_);
  intrinsics_.fx = msg->k[0];
  intrinsics_.cx = msg->k[2];
  intrinsics_.fy = msg->k[4];
  intrinsics_.cy = msg->k[5];
  intrinsics_.width = static_cast<int>(msg->width);
  intrinsics_.height = static_cast<int>(msg->height);
}

geometry_msgs::msg::PoseStamped TetraChargingDock::getStagingPose(
  const geometry_msgs::msg::Pose & pose, const std::string & frame)
{
  // 지난 도킹이 staging 직접 주행 중에 취소·실패로 끝났으면 남은 주행을 버린다
  direct_staging_.active = false;
  if (isUndockRequest(pose, frame)) {
    // 후진 도킹이면 Jazzy 서버가 뒤집지 않은 로봇 방향을 도크 방향으로 돌려 staging 이 충전기 반대쪽에 서게 한다 (backward_projection.hpp)
    geometry_msgs::msg::Pose dock_like = pose;
    dock_like.orientation = nav2_util::geometry_utils::orientationAroundZAxis(
      undockDockYaw(tf2::getYaw(pose.orientation), jazzy_backward_fix_));
    auto staging = SimpleChargingDock::getStagingPose(dock_like, frame);
    // 관제가 준비 지점까지 거리를 넣었으면 거기까지 한 번에 나온다 (undock_extension.hpp)
    undock_distance_.extend(staging, dock_like, pose);
    return staging;
  }
  undock_distance_.clear();
  if (isRetryingApproach()) {
    // 재시도(resetApproach): 도킹 서버는 초기 인식 없이 바로 접근(approachDock)으로 들어가 getRefinedPose 가 false 면
    // 그 자리에서 검출 실패(904)로 끝낸다. 예전처럼 탐색 상태를 지우면 가운데 맞추기·확인·탐색이 false 를 내, 재시도가
    // 시작하자마자 실패하고 실제 이유(충돌 905 등) 대신 904 가 남았다 (실기 MH 2026-12-01 07:25, 08:56).
    // 첫 시도에서 이미 확인한 태그라 재시도는 확인·탐색 없이 바로 접근한다. 고정 yaw 도 첫 시도 값을 이어 쓴다
    tag_search_.markSeen();
  } else {
    // 새 도킹: 지난 도킹의 탐색 상태·고정 yaw·고른 태그·마지막 검출 자세를 쓰지 않는다.
    // 마지막 검출 자세는 예전에는 blind_approach_timeout(8 s)이 지난 도킹 값을 막았지만, 계속 진입(lost_tag_continue)은 시간을 보지 않는다
    resetTagSearch();
    last_detected_dock_pose_ = geometry_msgs::msg::PoseStamped();
    push_logged_.store(false);
    resetLostTagRecovery();
    resetContactReseat();
    locked_yaw_valid_ = false;
    session_tag_id_.store(-1);
    line_tracker_.resetSession();
  }
  // 라이다 모드는 등록된 도크 자세 + staging_x_offset 에서 시작한다. 홈은 1 m 넘으면 잘 안 보여 태그 staging 처럼 멀리서 축을 잡지 못한다
  if (!tag_staging_ || isLidarSource(detectionSource())) {
    return SimpleChargingDock::getStagingPose(pose, frame);
  }
  // 직접 주행(tag_staging_direct)은 odom(도킹 서버 fixed_frame)에서 낸다. 재시도 때 도킹 서버가 자기 제어기로
  // staging 에 되돌아가는 것도 이 자세라, 처음부터 끝까지 AMCL(map) 을 거치지 않는다
  const std::string & staging_frame = direct_staging_.enabled ?
    direct_staging_.frame : (tag_staging_frame_.empty() ? frame : tag_staging_frame_);
  // getStagingPose 는 dock id 를 받지 않는다. 보이는 태그 중 목표 도크 자세에 가장 가까운 것으로 staging 을 구한다
  // (재시도는 첫 시도에서 고른 태그를 그대로 쓴다)
  geometry_msgs::msg::PoseStamped goal_dock;
  goal_dock.header.frame_id = frame;
  goal_dock.pose = pose;
  const std::string tag_frame = dockTagFrame("", goal_dock);
  TagDockEstimate estimate;
  if (!estimateDockFromTag(staging_frame, tag_frame, estimate)) {
    RCLCPP_WARN(node_->get_logger(), "Tag staging unavailable, staging from the goal dock pose");
    return SimpleChargingDock::getStagingPose(pose, frame);
  }

  const double distance = stagingDistanceFor(estimate);
  const DockSample & dock = estimate.dock;
  rememberStagingYaw(dock, staging_frame);
  geometry_msgs::msg::PoseStamped staging;
  staging.header.frame_id = staging_frame;
  staging.header.stamp = node_->now();
  staging.pose.position.x = dock.x - std::cos(dock.yaw) * distance;
  staging.pose.position.y = dock.y - std::sin(dock.yaw) * distance;
  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, dock.yaw + staging_yaw_offset_);
  staging.pose.orientation = tf2::toMsg(orientation);

  RCLCPP_INFO(
    node_->get_logger(),
    "Tag staging: dock (%.2f, %.2f, %.2f rad) in %s from %zu samples, staging %.2f m before the dock "
    "at (%.2f, %.2f)", dock.x, dock.y, dock.yaw, staging_frame.c_str(), estimate.samples, distance,
    staging.pose.position.x, staging.pose.position.y);
  // 실제로 설 자리를 보여 준다 (아래에서 로봇 자세로 바꿔 돌려줘도)
  staging_pose_pub_->publish(staging);

  geometry_msgs::msg::PoseStamped robot_pose;
  if (robotOnApproachLine(dock, staging_frame, distance, robot_pose)) {
    // 도킹 서버는 로봇이 staging 자세 허용 범위 안이면 Nav2 주행을 건너뛴다
    staging = robot_pose;
  } else if (!isRetryingApproach() && beginDirectStaging(staging, robot_pose)) {
    // 여기서도 Nav2 를 건너뛰게 하고, staging 까지는 초기 인식 동안 getRefinedPose 가 odom 으로 몬다 (direct_staging.cpp).
    // 재시도(resetApproach)는 도킹 서버가 자기 제어기로 이 staging(odom)에 되돌아가므로 그대로 둔다
    staging = robot_pose;
  }
  return staging;
}

bool TetraChargingDock::isUndockRequest(const geometry_msgs::msg::Pose & pose, const std::string & frame)
{
  try {
    auto robot = tf2_buffer_->lookupTransform(frame, base_frame_id_, tf2::TimePointZero);
    return std::hypot(
      pose.position.x - robot.transform.translation.x,
      pose.position.y - robot.transform.translation.y) < kUndockPoseTolerance;
  } catch (const tf2::TransformException &) {
    return false;
  }
}

double TetraChargingDock::stagingDistanceFor(const TagDockEstimate & estimate)
{
  StagingViewInputs inputs;
  {
    std::lock_guard<std::mutex> lock(intrinsics_mutex_);
    inputs.intrinsics = intrinsics_;
  }
  if (!inputs.intrinsics.valid()) {
    return tag_staging_distance_;
  }
  try {
    auto optical_from_base = tf2_buffer_->lookupTransform(camera_frame_, base_frame_id_, tf2::TimePointZero);
    tf2::fromMsg(optical_from_base.transform, inputs.optical_from_base);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "Tag staging: camera TF unavailable (%s)", ex.what());
    return tag_staging_distance_;
  }
  inputs.tag_ahead_of_dock = -(external_detection_translation_x_ + dock_offset_x_);
  inputs.tag_lateral = -(external_detection_translation_y_ + dock_offset_y_);
  inputs.tag_height = estimate.tag_height;
  inputs.backward = std::cos(staging_yaw_offset_) < 0.0;
  inputs.tag_size = activeMarkerSize();
  inputs.margin_px = tag_image_margin_;
  inputs.min_pixels = tag_min_pixels_;
  const double distance = chooseStagingDistance(
    inputs, tag_staging_distance_, tag_staging_distance_min_, tag_staging_distance_max_);

  // 직선 접근 중 태그가 영상에 온전히 남는 가장 가까운 거리. 이보다 가까우면 blind_approach 가 이어받아야 한다
  inputs.margin_px = 0.0;
  double visible_until = distance;
  while (visible_until > 0.0 && projectTagAtStaging(inputs, visible_until - 0.01).in_view) {
    visible_until -= 0.01;
  }
  const auto view = projectTagAtStaging(inputs, distance);
  RCLCPP_INFO(
    node_->get_logger(),
    "Tag staging view: tag %.0f px wide at %.2f m, fully visible down to %.2f m before the dock "
    "(blind approach %.2f m)", view.pixel_width, distance, visible_until, blind_approach_distance_);
  if (visible_until > blind_approach_distance_) {
    RCLCPP_WARN(
      node_->get_logger(),
      "Tag leaves the image %.2f m before the dock but blind_approach_distance is %.2f m",
      visible_until, blind_approach_distance_);
  }
  return distance;
}

// 도크 축 기준 로봇 위치: along 은 도크 앞(로봇 쪽)이 음수, lateral 은 축에서 옆으로 벗어난 거리
bool TetraChargingDock::robotOnApproachLine(
  const DockSample & dock, const std::string & frame, double staging_distance,
  geometry_msgs::msg::PoseStamped & robot_pose)
{
  try {
    auto robot = tf2_buffer_->lookupTransform(frame, base_frame_id_, tf2::TimePointZero);
    const double dx = robot.transform.translation.x - dock.x;
    const double dy = robot.transform.translation.y - dock.y;
    ApproachLineOffset offset;
    offset.front = -(std::cos(dock.yaw) * dx + std::sin(dock.yaw) * dy);
    offset.lateral = -std::sin(dock.yaw) * dx + std::cos(dock.yaw) * dy;
    // 후진 도킹(M)은 staging_yaw_offset 이 pi 라 로봇이 도크 yaw 와 반대로 선다. staging 자세 heading 과 비교한다
    offset.heading = angles::normalize_angle(
      tf2::getYaw(robot.transform.rotation) - (dock.yaw + staging_yaw_offset_));
    const bool on_axis = offset.front > 0.0 && offset.front <= staging_distance + 0.05 &&
      std::abs(offset.lateral) <= tag_staging_skip_lateral_ && std::abs(offset.heading) <= tag_staging_skip_yaw_;
    // 재시도는 가운데 맞추기 없이 바로 접근한다. 여기까지 왔으면 방금 이 자리에서 태그를 추정했으므로(시야 안) 탐색 각도 안의 heading 이면 된다
    const bool retry_here = !on_axis && isRetryingApproach() &&
      canRetryInPlace(offset, staging_distance, std::max(tag_search_angle_, tag_staging_skip_yaw_));
    if (!on_axis && !retry_here) {
      return false;
    }
    robot_pose.header.frame_id = frame;
    robot_pose.header.stamp = node_->now();
    robot_pose.pose.position.x = robot.transform.translation.x;
    robot_pose.pose.position.y = robot.transform.translation.y;
    robot_pose.pose.orientation = robot.transform.rotation;
    RCLCPP_INFO(
      node_->get_logger(), "Tag staging: %s (%.2f m ahead, %.3f m off, %.3f rad), approaching from here",
      on_axis ? "already on the dock axis" : "retrying next to the staging pose",
      offset.front, offset.lateral, offset.heading);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(node_->get_logger(), "Tag staging: robot pose unavailable (%s)", ex.what());
    return false;
  }
}

bool TetraChargingDock::isRetryingApproach()
{
  // 실패 예외 → resetApproach 는 같은 제어 주기 안에서 일어난다. 접점 기다림(waitForCharge)이 시간 초과로 끝난 재시도도
  // 잡도록 접근 시각만이 아니라 그 뒤 isCharging 호출까지 본다. 예전에는 5 초 기다린 뒤의 재시도를 새 도킹으로 보아
  // staging 직접 주행을 시작했고, 도킹 서버가 바로 접근으로 들어가 904 로 끝났다 (실기 M 2026-12-21 12:19)
  constexpr int64_t kRetryWindowNs = 1000000000;
  const int64_t last_ns = approach_activity_ns_.load();
  if (last_ns == 0) {
    return false;
  }
  return node_->now().nanoseconds() - last_ns < kRetryWindowNs;
}

}  // namespace tetra_docking
