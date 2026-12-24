// 리프트 포트(ㄷ 자) 입구 앞 정렬 (TetraLiftDock, detection_source: lidar, pocket_align: true)
//
// 포트 다리 사이 여유가 로봇 양옆 4~5 cm 뿐이다(M). 예전에는 스캔으로 포트를 찾자마자 도크 자세를 내주고
// 도킹 서버의 graceful 제어기가 staging(AMCL 기준)에서 비스듬히 들어가며 옆 오차를 줄이게 두었다. 실기 M 2026-12-15:
// staging 이 축에서 약 10 cm 옆이라 입구에서 왼쪽 여유 -6 cm 로 멈췄다(여유 검사), 재시도는 staging 으로 돌아가다 충돌로 끝났다.
// 이제 초기 인식 루프(doInitialPerception, 매 주기 getRefinedPose) 동안 플러그인이 직접 몬다 (태그 staging 직접 주행 direct_staging.cpp 와 같은 방식):
//   1. 멈춰서 settle_time 동안 새 검출이 settle_detections 번 쌓이게 기다린 뒤 포트 프레임에서 로봇 자세를 잰다.
//   2. 축에서 accept_lateral·accept_yaw 안이면 정렬 끝 → 도크 자세를 내주고 graceful 제어기가 거의 곧게 들어간다.
//   3. 아니면 축 위 입구 앞 자리(pocketAlignTarget)로 제자리 회전 → 직진 → 제자리 회전 (planDirectStagingStep, odom) 하고 1 로.
//      자리는 포트 프레임으로 정해 두고 매 주기 지금 포트 추정(odom, 스캔마다 평활)으로 옮겨 쓴다.
// max_attempts 번 해도 안 되거나 timeout 이 지나면 905. 남은 경로는 local costmap·footprint 로 매 주기 보고 막히면 서서 기다린다.
// 그동안 getRefinedPose 는 false 라 서버는 초기 인식에 머문다: initial_perception_timeout 은 timeout 보다 길어야 한다 (tetra_config).
#include "tetra_docking/tetra_lift_dock.hpp"

#include <algorithm>
#include <cmath>

#include "angles/angles.h"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "nav2_util/node_utils.hpp"
#include "opennav_docking_core/docking_exceptions.hpp"
#include "tetra_docking/undock_extension.hpp"
#include "tf2/utils.h"

namespace tetra_docking
{

namespace
{
// getRefinedPose 가 이보다 최근에 불렸으면 getStagingPose 는 같은 목표의 재시도다 (lift_pocket.cpp kNewSessionGap 과 같은 값)
constexpr double kRetryGap = 2.0;
// 들어간 것으로 보는 앞 끝 위치 (입구 앞 m). 이보다 안쪽이면 정렬하지 않고 예전처럼 그대로 들어간다
constexpr double kEnteredMargin = 0.02;

Pose2d toPose2d(const PocketPose & p)
{
  return {p.x, p.y, p.yaw};
}

template<typename T>
T declareAndGet(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name, const T & default_value)
{
  nav2_util::declare_parameter_if_not_declared(node, name, rclcpp::ParameterValue(default_value));
  return node->get_parameter(name).get_value<T>();
}
}  // namespace

void TetraLiftDock::configurePocketAlign(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  auto & a = pocket_align_;
  a.enabled = declareAndGet<bool>(node, name + ".pocket_align", false);
  a.params.approach_distance = declareAndGet<double>(node, name + ".pocket_align_distance", 0.30);
  a.params.min_forward_run = declareAndGet<double>(node, name + ".pocket_align_min_forward_run", 0.15);
  a.params.back_off = declareAndGet<double>(node, name + ".pocket_align_back_off", 0.25);
  a.params.accept_lateral = declareAndGet<double>(node, name + ".pocket_align_accept_lateral", 0.02);
  a.params.accept_yaw = declareAndGet<double>(node, name + ".pocket_align_accept_yaw", 0.03);
  a.params.front = footprint_.front;
  // 주행 허용은 받아들이는 허용보다 좁게 둔다: 멈춘 뒤 다시 재면 검출 흔들림만큼 벗어나 보인다
  a.limits.xy_tolerance = declareAndGet<double>(node, name + ".pocket_align_xy_tolerance", 0.008);
  a.limits.yaw_tolerance = declareAndGet<double>(node, name + ".pocket_align_yaw_tolerance", 0.012);
  a.limits.linear_speed = declareAndGet<double>(node, name + ".pocket_align_linear_speed", 0.08);
  a.limits.angular_speed = declareAndGet<double>(node, name + ".pocket_align_angular_speed", 0.3);
  a.settle_time = declareAndGet<double>(node, name + ".pocket_align_settle_time", 0.6);
  a.settle_detections = declareAndGet<int>(node, name + ".pocket_align_settle_detections", 5);
  a.max_attempts = declareAndGet<int>(node, name + ".pocket_align_max_attempts", 3);
  a.timeout = declareAndGet<double>(node, name + ".pocket_align_timeout", 35.0);
  a.stall_time = declareAndGet<double>(node, name + ".pocket_align_stall_time", 2.0);
  // 카메라 마커 방식도 같은 정렬을 쓴다 (src/lift_marker_align.cpp). 둘 중 하나라도 켜면 충돌 검사를 만든다
  marker_align_enabled_ = declareAndGet<bool>(node, name + ".marker_align", false);
  marker_registered_yaw_ = declareAndGet<bool>(node, name + ".marker_use_registered_yaw", false);
  marker_registered_yaw_max_diff_ = declareAndGet<double>(node, name + ".marker_registered_yaw_max_diff", 0.35);
  if (!a.enabled && !marker_align_enabled_) {
    return;
  }
  // 도킹 제어기의 충돌 검사와 같은 토픽 (opennav_docking Controller 가 같은 이름으로 선언한다)
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.costmap_topic", rclcpp::ParameterValue(std::string("local_costmap/costmap_raw")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.footprint_topic", rclcpp::ParameterValue(std::string("local_costmap/published_footprint")));
  const auto costmap_topic = node->get_parameter("controller.costmap_topic").as_string();
  const auto footprint_topic = node->get_parameter("controller.footprint_topic").as_string();
  align_costmap_sub_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);
  align_footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
    node, footprint_topic, *tf2_buffer_, base_frame_id_, 0.1);
  align_collision_checker_ = std::make_unique<nav2_costmap_2d::CostmapTopicCollisionChecker>(
    *align_costmap_sub_, *align_footprint_sub_, name + "_pocket_align");
}

geometry_msgs::msg::PoseStamped TetraLiftDock::getStagingPose(
  const geometry_msgs::msg::Pose & pose, const std::string & frame)
{
  // 도킹 서버는 처음과 재시도(resetApproach) 앞에서 부른다. 재시도는 초기 인식 없이 접근하므로 정렬할 수 없다
  const auto recent = [this](const rclcpp::Time & last) {
      return last.nanoseconds() != 0 && (node_->now() - last).seconds() < kRetryGap;
    };
  const bool retry = recent(last_pocket_refine_) || recent(last_marker_refine_);
  geometry_msgs::msg::PoseStamped on_axis;
  if (!retry && undockStagingOnAxis(pose, frame, on_axis)) {
    undock_distance_.extend(on_axis, marker_dock_.pose, pose);
    return on_axis;
  }
  if (!retry && isUndockRequest(pose, frame)) {
    auto staging = SimpleNonChargingDock::getStagingPose(pose, frame);
    undock_distance_.extend(staging, pose, pose);
    return staging;
  }
  undock_distance_.clear();
  pocket_align_.skip_next_session = retry;
  marker_retry_ = retry;
  // 마커 방식이 방향을 빌려 쓰는 등록 작업대 자세 (지도 프레임). 처음과 재시도 모두 같은 등록 자세로 불린다
  registered_dock_.header.frame_id = frame;
  registered_dock_.header.stamp = rclcpp::Time(0);
  registered_dock_.pose = pose;
  if (!retry) {
    registered_yaw_fixed_.reset();
    wall_yaw_locked_ = false;
    pocket_center_locked_ = false;
  }
  geometry_msgs::msg::PoseStamped here;
  if (retry && retryStagingHere(pose, frame, here)) {
    return here;
  }
  return SimpleNonChargingDock::getStagingPose(pose, frame);
}

// 언도킹은 로봇 자신의 자세를 도크 자세로 넘긴다. 도킹은 등록 자세(staging 에서 떨어진 곳)라 겹치지 않는다
bool TetraLiftDock::isUndockRequest(const geometry_msgs::msg::Pose & pose, const std::string & frame)
{
  PocketPose robot;
  return lookupPose2d(frame, base_frame_id_, robot) &&
         std::hypot(pose.position.x - robot.x, pose.position.y - robot.y) < kUndockPoseTolerance;
}

// 언도킹: Jazzy 는 지금 로봇 자세(고정 프레임)를 도크 자세로 보고 그 방향으로 staging 을 잡아, 몇 도 비뚤게 선 로봇이
// 1.4 m 뒤에서 옆으로 십여 cm 벗어났다 (실기 H 2026-12-22 15:50: 접근 지점 옆 벽에서 26 cm 에 서서 충돌 감시가 회전·후진을 막음).
// 이번에 마커로 고정한 도크 자세(다리·벽 축) 위에 서 있으면 그 축의 staging 으로 물러난다. 도킹은 지도 프레임 등록 자세로 불러 갈리지 않는다
bool TetraLiftDock::undockStagingOnAxis(
  const geometry_msgs::msg::Pose & pose, const std::string & frame, geometry_msgs::msg::PoseStamped & staging)
{
  constexpr double kMaxDistanceFromDock = 0.3;
  if (!marker_locked_ || !marker_dock_valid_ || marker_dock_.header.frame_id != frame) {
    return false;
  }
  // 서서 한 번 다시 잰다: 도킹을 마친 뒤 odom 방향이 작업대와 몇 도 어긋나 있으면 그 축으로 나와 또 비뚤었다 (17:03).
  // 로봇이 서 있어 스캔과 TF 가 맞으므로 잰 값을 그대로 쓴다 (한 번에 12 도·10 cm 까지)
  {
    AxisFollowParams standing;
    standing.max_yaw = 0.21;
    standing.max_lateral = 0.10;
    standing.max_depth = 0.10;
    standing.gain = 1.0;
    follow_scan_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    followWorkstationAxis(standing, "before undocking");
  }
  const double dx = pose.position.x - marker_dock_.pose.position.x;
  const double dy = pose.position.y - marker_dock_.pose.position.y;
  if (std::hypot(dx, dy) > kMaxDistanceFromDock) {
    return false;
  }
  const double axis_yaw = tf2::getYaw(marker_dock_.pose.orientation);
  RCLCPP_INFO(
    node_->get_logger(),
    "Lift dock: undocking along the locked workstation axis (robot %.3f m off the axis, heading %.1f deg off)",
    -std::sin(axis_yaw) * dx + std::cos(axis_yaw) * dy,
    angles::to_degrees(angles::shortest_angular_distance(axis_yaw, tf2::getYaw(pose.orientation))));
  staging = SimpleNonChargingDock::getStagingPose(marker_dock_.pose, frame);
  return true;
}

// 새 도킹 목표(refineFromPocket 이 기억한 포트를 버릴 때)마다 부른다
void TetraLiftDock::resetPocketAlign(bool enabled)
{
  auto & a = pocket_align_;
  a.stage = (enabled && !a.skip_next_session) ? PocketAlignStage::kIdle : PocketAlignStage::kDone;
  a.skip_next_session = false;
  a.attempts = 0;
  a.linear = 0.0;
  a.angular = 0.0;
}

// true 면 아직 정렬하는 중이라 이번 주기는 도크 자세를 내지 않는다
bool TetraLiftDock::alignBeforeEntry(const PocketPose & robot_in_fixed, const rclcpp::Time & now)
{
  auto & a = pocket_align_;
  if (a.stage == PocketAlignStage::kDone) {
    return false;
  }
  const PocketPose robot_in_pocket = composePose(invertPose(pocket_in_fixed_), robot_in_fixed);
  if (a.stage == PocketAlignStage::kIdle) {
    if (!canAlignBeforeEntry(robot_in_pocket, footprint_.front, kEnteredMargin)) {
      RCLCPP_INFO(node_->get_logger(), "Pocket: robot already at the entrance (%.3f m), entering without aligning", robot_in_pocket.x);
      a.stage = PocketAlignStage::kDone;
      return false;
    }
    a.started = now;
    a.stage = PocketAlignStage::kSettling;
    a.settle_started = now;
    a.detections_at_settle = pocket_detections_;
  }
  if ((now - a.started).seconds() > a.timeout) {
    failAlign("timed out");
  }
  if (a.stage == PocketAlignStage::kSettling) {
    return settleAndPlanAlign(robot_in_pocket, now);
  }
  return driveAlign(robot_in_fixed, now);
}

bool TetraLiftDock::settleAndPlanAlign(const PocketPose & robot_in_pocket, const rclcpp::Time & now)
{
  auto & a = pocket_align_;
  publishAlignCommand(0.0, 0.0, now);
  if ((now - a.settle_started).seconds() < a.settle_time || pocket_detections_ - a.detections_at_settle < a.settle_detections) {
    if ((now - a.settle_started).seconds() > 3.0) {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 2000, "Pocket: standing for detections (%d of %d new in %.1f s)",
        pocket_detections_ - a.detections_at_settle, a.settle_detections, (now - a.settle_started).seconds());
    }
    return true;
  }
  if (pocketAligned(robot_in_pocket, a.params)) {
    RCLCPP_INFO(
      node_->get_logger(), "Pocket: aligned %.3f m from the axis, %.2f deg, front %.3f m before the entrance after %.1f s; entering",
      robot_in_pocket.y, angles::to_degrees(robot_in_pocket.yaw), -(robot_in_pocket.x + footprint_.front),
      (now - a.started).seconds());
    a.stage = PocketAlignStage::kDone;
    return false;
  }
  if (a.attempts >= a.max_attempts) {
    failAlign("still " + std::to_string(robot_in_pocket.y) + " m off the axis after " + std::to_string(a.attempts) + " tries");
  }
  a.target_in_pocket = pocketAlignTarget(robot_in_pocket, a.params);
  a.reverse = shouldReverseToTarget(toPose2d(robot_in_pocket), toPose2d(a.target_in_pocket), a.limits.xy_tolerance);
  a.phase = DirectStagingPhase::kTurnToPath;
  a.stage = PocketAlignStage::kDriving;
  a.progress_pose = composePose(pocket_in_fixed_, robot_in_pocket);
  a.progress_at = now;
  ++a.attempts;
  RCLCPP_INFO(
    node_->get_logger(), "Pocket: robot %.3f m off the axis, %.2f deg, %.3f m before the entrance; driving %s to the axis at %.3f m (try %d/%d)",
    robot_in_pocket.y, angles::to_degrees(robot_in_pocket.yaw), -(robot_in_pocket.x + footprint_.front),
    a.reverse ? "backward" : "forward", -(a.target_in_pocket.x + footprint_.front), a.attempts, a.max_attempts);
  return true;
}

bool TetraLiftDock::driveAlign(const PocketPose & robot_in_fixed, const rclcpp::Time & now)
{
  auto & a = pocket_align_;
  const Pose2d robot = toPose2d(robot_in_fixed);
  const Pose2d target = toPose2d(composePose(pocket_in_fixed_, a.target_in_pocket));
  const DirectStagingCommand command = planDirectStagingStep(robot, target, a.phase, a.reverse, a.limits);
  if (command.next_phase == DirectStagingPhase::kArrived) {
    publishAlignCommand(0.0, 0.0, now);
    a.stage = PocketAlignStage::kSettling;
    a.settle_started = now;
    a.detections_at_settle = pocket_detections_;
    return true;
  }
  if (!isAlignPathClear(robot, target)) {
    publishAlignCommand(0.0, 0.0, now);
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "Pocket: path to the alignment pose is blocked, waiting");
    return true;
  }
  if (alignProgressed(a.progress_pose, robot_in_fixed, 0.003, 0.005)) {
    a.progress_pose = robot_in_fixed;
    a.progress_at = now;
  } else if ((now - a.progress_at).seconds() > a.stall_time) {
    // 무거운 H 는 아주 작은 명령에 서 있는다. 여기서 버티면 정렬 시간을 다 쓴다: 서서 다시 재 허용 안이면 들어간다
    RCLCPP_WARN(
      node_->get_logger(), "Pocket: alignment drive made no progress for %.1f s (phase %d, %.3f m and %.1f deg to go); measuring again",
      a.stall_time, static_cast<int>(command.next_phase), std::hypot(target.x - robot.x, target.y - robot.y),
      angles::to_degrees(angles::shortest_angular_distance(robot.yaw, target.yaw)));
    publishAlignCommand(0.0, 0.0, now);
    a.stage = PocketAlignStage::kSettling;
    a.settle_started = now;
    a.detections_at_settle = pocket_detections_;
    return true;
  }
  if ((now - a.drive_logged).seconds() > 2.0) {
    a.drive_logged = now;
    RCLCPP_INFO(
      node_->get_logger(), "Pocket: aligning (phase %d) %.3f m and %.1f deg to go, cmd %.3f m/s %.3f rad/s",
      static_cast<int>(command.next_phase), std::hypot(target.x - robot.x, target.y - robot.y),
      angles::to_degrees(angles::shortest_angular_distance(robot.yaw, target.yaw)), command.linear, command.angular);
  }
  a.phase = command.next_phase;
  // 주기가 늦어도 한 번에 크게 오르지 않게 0.1 s 로 자른다 (direct_staging.cpp 와 같음)
  const double dt = std::clamp((now - a.commanded).seconds(), 0.0, 0.1);
  publishAlignCommand(
    rampVelocity(a.linear, command.linear, kDirectStagingLinearAccel * dt),
    rampVelocity(a.angular, command.angular, kDirectStagingAngularAccel * dt), now);
  return true;
}

// costmap 이나 footprint 를 아직 못 받았으면 막힌 것으로 본다 (모르는 채로 움직이지 않는다)
bool TetraLiftDock::isAlignPathClear(const Pose2d & robot, const Pose2d & target)
{
  if (!align_collision_checker_) {
    return false;
  }
  const auto & a = pocket_align_;
  bool fetch = true;
  for (const auto & sample : sampleDirectStagingPath(robot, target, a.phase, a.reverse, a.limits.xy_tolerance)) {
    geometry_msgs::msg::Pose2D pose;
    pose.x = sample.x;
    pose.y = sample.y;
    pose.theta = sample.yaw;
    if (!align_collision_checker_->isCollisionFree(pose, fetch)) {
      return false;
    }
    fetch = false;
  }
  return true;
}

void TetraLiftDock::publishAlignCommand(double linear, double angular, const rclcpp::Time & now)
{
  pocket_align_.linear = linear;
  pocket_align_.angular = angular;
  pocket_align_.commanded = now;
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = linear;
  cmd.angular.z = angular;
  stop_pub_->publish(cmd);
}

void TetraLiftDock::failAlign(const std::string & reason)
{
  publishAlignCommand(0.0, 0.0, node_->now());
  pocket_align_.stage = PocketAlignStage::kDone;
  RCLCPP_ERROR(node_->get_logger(), "Pocket: could not line up with the lift port axis (%s)", reason.c_str());
  throw opennav_docking_core::FailedToControl("Could not line up with the lift port before entering");
}

}  // namespace tetra_docking
