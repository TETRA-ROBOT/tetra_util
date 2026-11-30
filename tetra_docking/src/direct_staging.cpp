// 태그 staging 직접 주행: 도킹을 시작할 때 태그가 보이면 태그로 구한 staging 자세(odom)까지 플러그인이 바로 몬다.
// 예전에는 도킹 서버가 Nav2(NavigateToPose)로 보냈다. Nav2 는 지도(map) 위에서 계획·주행해 AMCL 에 묶인다:
// 움직이는 동안 AMCL 이 보정하면 staging 이 실제 태그 축에서 벗어났고(도착 허용 xy 0.1 m 와 함께 축에서 10~15 cm),
// 위치를 잃으면 계획부터 실패했다. odom 은 태그를 본 뒤 1 m 안팎을 움직이는 동안 거의 흐르지 않아 태그 기준 자리에 선다.
// 주행은 제자리 회전 → 직진(바로 뒤면 후진) → 제자리 회전이다 (direct_staging_plan.cpp).
// 도킹 서버는 staging 허용 범위 안이라고 보고 초기 인식(doInitialPerception)으로 넘어가고, 그 루프가 매 주기
// getRefinedPose 를 부르는 동안 여기서 속도를 낸다. 그래서 취소·선점은 도킹 서버가 매 주기 그대로 본다.
// 장애물은 도킹 제어기(use_collision_detection)와 같은 local costmap·footprint 로 남은 경로를 매 주기 다시 본다
#include "tetra_docking/tetra_charging_dock.hpp"
#include "nav2_util/node_utils.hpp"
#include "opennav_docking_core/docking_exceptions.hpp"
#include "geometry_msgs/msg/pose2_d.hpp"
#include "angles/angles.h"

#include <algorithm>
#include <cmath>

namespace tetra_docking
{

namespace
{
// 도착한 뒤 이만큼 0 속도로 서 있다가 태그를 확인한다. 멈추는 중의 검출로는 확인 표본이 흔들린다
constexpr double kDirectStagingSettleTime = 0.3;
}  // namespace

void TetraChargingDock::configureDirectStaging(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  auto param = [&](const std::string & key, const rclcpp::ParameterValue & value, auto & target) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, value);
      node->get_parameter(name + "." + key, target);
    };
  // 꺼 두면 예전처럼 도킹 서버가 Nav2 로 staging 에 보낸다
  param("tag_staging_direct", rclcpp::ParameterValue(false), direct_staging_.enabled);
  param("tag_staging_direct_linear_speed", rclcpp::ParameterValue(0.15), direct_staging_.linear_speed);
  param("tag_staging_direct_angular_speed", rclcpp::ParameterValue(0.4), direct_staging_.angular_speed);
  // 이 안에 서지 못하면 905 로 끝낸다. 도킹 서버 initial_perception_timeout 은 이 시간 + 태그 확인·탐색 시간이어야 한다
  param("tag_staging_direct_timeout", rclcpp::ParameterValue(20.0), direct_staging_.timeout);
  // staging 이 이보다 멀면 예전처럼 Nav2 로 간다 (멀리서는 지도 위 계획으로 장애물을 돌아가야 한다)
  param("tag_staging_direct_max_distance", rclcpp::ParameterValue(1.0), direct_staging_.max_distance);
  if (!direct_staging_.enabled) {
    return;
  }

  // 도킹 서버가 접근에 쓰는 고정 프레임(odom)에서 몬다. local costmap 도 이 프레임이다
  nav2_util::declare_parameter_if_not_declared(node, "fixed_frame", rclcpp::ParameterValue(std::string("odom")));
  node->get_parameter("fixed_frame", direct_staging_.frame);

  // 도킹 제어기의 충돌 검사와 같은 토픽을 본다 (opennav_docking Controller 가 같은 이름으로 선언한다)
  std::string costmap_topic;
  std::string footprint_topic;
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.costmap_topic", rclcpp::ParameterValue(std::string("local_costmap/costmap_raw")));
  nav2_util::declare_parameter_if_not_declared(
    node, "controller.footprint_topic", rclcpp::ParameterValue(std::string("local_costmap/published_footprint")));
  node->get_parameter("controller.costmap_topic", costmap_topic);
  node->get_parameter("controller.footprint_topic", footprint_topic);
  direct_costmap_sub_ = std::make_unique<nav2_costmap_2d::CostmapSubscriber>(node, costmap_topic);
  direct_footprint_sub_ = std::make_unique<nav2_costmap_2d::FootprintSubscriber>(
    node, footprint_topic, *tf2_buffer_, base_frame_id_, 0.1);
  direct_collision_checker_ = std::make_unique<nav2_costmap_2d::CostmapTopicCollisionChecker>(
    *direct_costmap_sub_, *direct_footprint_sub_, name + "_direct_staging");

  // 도킹 서버·태그 탐색과 같은 cmd_vel(리매핑 cmd_vel_nav2)로 낸다. 취소되면 도킹 서버가 같은 토픽에 0 을 낸다
  direct_staging_cmd_pub_ = rclcpp::create_publisher<geometry_msgs::msg::Twist>(
    node->get_node_topics_interface(), "cmd_vel", rclcpp::QoS(1));
}

DirectStagingLimits TetraChargingDock::directStagingLimits() const
{
  // 자리·방향 허용은 "이미 도크 축 위"로 보는 기준(tag_staging_skip_*)과 같다: 직접 주행으로 선 자리도 축 위다
  DirectStagingLimits limits;
  limits.linear_speed = direct_staging_.linear_speed;
  limits.angular_speed = direct_staging_.angular_speed;
  limits.xy_tolerance = tag_staging_skip_lateral_;
  limits.yaw_tolerance = tag_staging_skip_yaw_;
  return limits;
}

// staging 을 직접 몰기로 했으면 true 와 지금 로봇 자세를 준다. 그 자세를 staging 으로 돌려주면 도킹 서버는 Nav2 를 건너뛴다
bool TetraChargingDock::beginDirectStaging(
  const geometry_msgs::msg::PoseStamped & staging, geometry_msgs::msg::PoseStamped & robot_pose)
{
  direct_staging_.active = false;
  if (!direct_staging_.enabled || staging.header.frame_id != direct_staging_.frame) {
    return false;
  }
  Pose2d robot;
  if (!lookupDirectStagingPose(robot)) {
    return false;
  }
  const Pose2d target{
    staging.pose.position.x, staging.pose.position.y, tf2::getYaw(staging.pose.orientation)};
  const double distance = std::hypot(target.x - robot.x, target.y - robot.y);
  if (distance > direct_staging_.max_distance) {
    RCLCPP_INFO(
      node_->get_logger(), "Tag staging is %.2f m away (direct limit %.2f m), staging with Nav2",
      distance, direct_staging_.max_distance);
    return false;
  }
  direct_staging_.reverse = shouldReverseToTarget(robot, target, directStagingLimits().xy_tolerance);
  direct_staging_.target = target;
  if (!isDirectStagingPathClear(robot, DirectStagingPhase::kTurnToPath)) {
    RCLCPP_WARN(node_->get_logger(), "Direct path to the tag staging pose is blocked in the local costmap, staging with Nav2");
    return false;
  }
  direct_staging_.phase = DirectStagingPhase::kTurnToPath;
  direct_staging_.started = node_->now();
  direct_staging_.linear = 0.0;
  direct_staging_.angular = 0.0;
  direct_staging_.commanded = direct_staging_.started;
  direct_staging_.active = true;

  robot_pose.header.frame_id = direct_staging_.frame;
  robot_pose.header.stamp = node_->now();
  robot_pose.pose.position.x = robot.x;
  robot_pose.pose.position.y = robot.y;
  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, robot.yaw);
  robot_pose.pose.orientation = tf2::toMsg(orientation);
  RCLCPP_INFO(
    node_->get_logger(), "Tag staging: driving %.2f m %s to (%.2f, %.2f, %.2f rad) in %s on odometry, without Nav2",
    distance, direct_staging_.reverse ? "backward" : "forward", target.x, target.y, target.yaw,
    direct_staging_.frame.c_str());
  return true;
}

// getRefinedPose 가 매 주기 먼저 부른다. true 면 아직 staging 으로 가는 중이라 이번 주기는 도크 자세를 내지 않는다
bool TetraChargingDock::driveDirectStaging()
{
  if (!direct_staging_.active) {
    return false;
  }
  const rclcpp::Time now = node_->now();
  const double elapsed = (now - direct_staging_.started).seconds();
  if (elapsed > direct_staging_.timeout) {
    direct_staging_.active = false;
    publishDirectStagingCommand(0.0, 0.0);
    RCLCPP_ERROR(
      node_->get_logger(), "Could not reach the tag staging pose within %.1f s, stopping docking",
      direct_staging_.timeout);
    throw opennav_docking_core::FailedToControl("Timed out driving to the tag staging pose");
  }
  Pose2d robot;
  if (!lookupDirectStagingPose(robot)) {
    publishDirectStagingCommand(0.0, 0.0);
    return true;
  }
  if (direct_staging_.phase == DirectStagingPhase::kArrived) {
    return settleAtDirectStaging(now, robot);
  }

  const DirectStagingCommand command = planDirectStagingStep(
    robot, direct_staging_.target, direct_staging_.phase, direct_staging_.reverse, directStagingLimits());
  if (command.next_phase == DirectStagingPhase::kArrived) {
    direct_staging_.phase = DirectStagingPhase::kArrived;
    direct_staging_.arrived = now;
    publishDirectStagingCommand(0.0, 0.0);
    return true;
  }
  // 사람이 앞을 지나갈 수 있어 남은 경로를 매 주기 다시 본다. 막히면 서서 기다린다 (시간 초과까지)
  if (!isDirectStagingPathClear(robot, command.next_phase)) {
    publishDirectStagingCommand(0.0, 0.0);
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000, "Path to the tag staging pose is blocked, waiting");
    return true;
  }
  direct_staging_.phase = command.next_phase;
  // 주기가 늦어도 한 번에 크게 오르지 않게 0.1 s 로 자른다
  const double dt = std::clamp((now - direct_staging_.commanded).seconds(), 0.0, 0.1);
  publishDirectStagingCommand(
    rampVelocity(direct_staging_.linear, command.linear, kDirectStagingLinearAccel * dt),
    rampVelocity(direct_staging_.angular, command.angular, kDirectStagingAngularAccel * dt));
  return true;
}

// 도착한 뒤 0 속도로 잠깐 서 있다가 주행을 끝낸다. true 면 아직 서서 기다리는 중
bool TetraChargingDock::settleAtDirectStaging(const rclcpp::Time & now, const Pose2d & robot)
{
  publishDirectStagingCommand(0.0, 0.0);
  if ((now - direct_staging_.arrived).seconds() < kDirectStagingSettleTime) {
    return true;
  }
  direct_staging_.active = false;
  const Pose2d & target = direct_staging_.target;
  RCLCPP_INFO(
    node_->get_logger(), "Tag staging reached in %.1f s (%.3f m, %.3f rad off), looking at the tag",
    (now - direct_staging_.started).seconds(), std::hypot(target.x - robot.x, target.y - robot.y),
    angles::normalize_angle(target.yaw - robot.yaw));
  return false;
}

bool TetraChargingDock::lookupDirectStagingPose(Pose2d & pose)
{
  try {
    const auto robot = tf2_buffer_->lookupTransform(direct_staging_.frame, base_frame_id_, tf2::TimePointZero);
    pose.x = robot.transform.translation.x;
    pose.y = robot.transform.translation.y;
    pose.yaw = tf2::getYaw(robot.transform.rotation);
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 1000, "Direct tag staging: robot pose unavailable (%s)", ex.what());
    return false;
  }
}

// costmap 이나 footprint 를 아직 못 받았으면 막힌 것으로 본다 (모르는 채로 움직이지 않는다)
bool TetraChargingDock::isDirectStagingPathClear(const Pose2d & robot, DirectStagingPhase phase)
{
  if (!direct_collision_checker_) {
    return false;
  }
  const auto path = sampleDirectStagingPath(
    robot, direct_staging_.target, phase, direct_staging_.reverse, directStagingLimits().xy_tolerance);
  bool fetch = true;
  for (const auto & sample : path) {
    geometry_msgs::msg::Pose2D pose;
    pose.x = sample.x;
    pose.y = sample.y;
    pose.theta = sample.yaw;
    if (!direct_collision_checker_->isCollisionFree(pose, fetch)) {
      RCLCPP_DEBUG(
        node_->get_logger(), "Direct tag staging: collision at (%.2f, %.2f, %.2f)", sample.x, sample.y, sample.yaw);
      return false;
    }
    // 같은 주기의 나머지 표본은 한 번 받은 costmap·footprint 로 본다
    fetch = false;
  }
  return true;
}

void TetraChargingDock::publishDirectStagingCommand(double linear, double angular)
{
  direct_staging_.linear = linear;
  direct_staging_.angular = angular;
  direct_staging_.commanded = node_->now();
  if (!direct_staging_cmd_pub_) {
    return;
  }
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = linear;
  cmd.angular.z = angular;
  direct_staging_cmd_pub_->publish(cmd);
}

}  // namespace tetra_docking
