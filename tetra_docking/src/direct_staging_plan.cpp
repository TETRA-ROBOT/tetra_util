// staging 직접 주행의 계산 (ROS 없이 테스트한다: test/test_direct_staging_plan.cpp). 로봇에 명령을 내는 쪽은 direct_staging.cpp
#include "tetra_docking/direct_staging_plan.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "angles/angles.h"

namespace tetra_docking
{

namespace
{
// 남은 각도·거리에 곱해 속도를 줄인다 (rad/s per rad, m/s per m). 끝에서 넘치지 않게 하는 감속이다
constexpr double kAngularGain = 1.5;
constexpr double kLinearGain = 1.0;
// 이보다 느리면 바퀴가 마찰로 선다 (태그 탐색이 0.05 rad/s 로 도는 것은 실기에서 확인했다)
constexpr double kMinAngularSpeed = 0.05;
constexpr double kMinLinearSpeed = 0.03;
// 직진을 시작하는 경로 방향 오차. 직진 중에는 방향을 계속 맞추므로 끝의 횡 오차는 이보다 작다
constexpr double kPathAlignAngle = 0.05;
// 직진 중 경로 방향과 이만큼 틀어지면 서서 다시 돈다
constexpr double kRealignAngle = 0.35;
// 충돌 검사 표본 간격 (costmap 해상도 0.05 m 와 같게)
constexpr double kSampleStepXy = 0.05;
constexpr double kSampleStepYaw = 0.1;

double distanceBetween(const Pose2d & a, const Pose2d & b)
{
  return std::hypot(b.x - a.x, b.y - a.y);
}

// 직진할 때 로봇이 향할 방향. 후진이면 목표 반대쪽을 본다
double pathHeading(const Pose2d & from, const Pose2d & to, bool reverse)
{
  const double bearing = std::atan2(to.y - from.y, to.x - from.x);
  return reverse ? angles::normalize_angle(bearing + M_PI) : bearing;
}

// 오차에 비례하되 [min_speed, max_speed] 크기로 자른 속도
double proportionalSpeed(double error, double gain, double min_speed, double max_speed)
{
  return std::copysign(std::clamp(std::abs(error) * gain, min_speed, max_speed), error);
}

DirectStagingCommand turnCommand(double error, DirectStagingPhase phase, const DirectStagingLimits & limits)
{
  DirectStagingCommand command;
  command.angular = proportionalSpeed(error, kAngularGain, kMinAngularSpeed, limits.angular_speed);
  command.next_phase = phase;
  return command;
}

// 직진 한 주기. 진행 방향으로 다 왔거나 지나쳤으면 값이 없다 (마지막 회전으로 넘어간다)
std::optional<DirectStagingCommand> driveCommand(
  const Pose2d & robot, const Pose2d & target, bool reverse, const DirectStagingLimits & limits)
{
  const double direction = reverse ? -1.0 : 1.0;
  const double along = direction *
    (std::cos(robot.yaw) * (target.x - robot.x) + std::sin(robot.yaw) * (target.y - robot.y));
  if (along <= limits.xy_tolerance) {
    return std::nullopt;
  }
  const double error = angles::normalize_angle(pathHeading(robot, target, reverse) - robot.yaw);
  if (std::abs(error) > kRealignAngle) {
    return turnCommand(error, DirectStagingPhase::kTurnToPath, limits);
  }
  DirectStagingCommand command;
  command.linear = direction * std::clamp(along * kLinearGain, kMinLinearSpeed, limits.linear_speed);
  // 목표 가까이에서는 경로 방향이 크게 흔들려 돌리지 않는다
  if (distanceBetween(robot, target) > 2.0 * limits.xy_tolerance) {
    command.angular = std::clamp(error * kAngularGain, -limits.angular_speed, limits.angular_speed);
  }
  command.next_phase = DirectStagingPhase::kDrive;
  return command;
}
}  // namespace

bool shouldReverseToTarget(const Pose2d & robot, const Pose2d & target, double xy_tolerance)
{
  const double distance = distanceBetween(robot, target);
  if (distance <= xy_tolerance || distance > kDirectStagingMaxReverse) {
    return false;
  }
  const double ahead = std::cos(robot.yaw) * (target.x - robot.x) + std::sin(robot.yaw) * (target.y - robot.y);
  return ahead < 0.0;
}

DirectStagingCommand planDirectStagingStep(
  const Pose2d & robot, const Pose2d & target, DirectStagingPhase phase, bool reverse,
  const DirectStagingLimits & limits)
{
  const double remaining = distanceBetween(robot, target);
  if ((phase == DirectStagingPhase::kTurnToPath || phase == DirectStagingPhase::kDrive) &&
    remaining <= limits.xy_tolerance)
  {
    phase = DirectStagingPhase::kTurnToHeading;
  }

  if (phase == DirectStagingPhase::kTurnToPath) {
    const double error = angles::normalize_angle(pathHeading(robot, target, reverse) - robot.yaw);
    if (std::abs(error) > kPathAlignAngle) {
      return turnCommand(error, DirectStagingPhase::kTurnToPath, limits);
    }
    phase = DirectStagingPhase::kDrive;
  }

  if (phase == DirectStagingPhase::kDrive) {
    if (const auto command = driveCommand(robot, target, reverse, limits)) {
      return *command;
    }
    phase = DirectStagingPhase::kTurnToHeading;
  }

  if (phase == DirectStagingPhase::kTurnToHeading) {
    const double error = angles::normalize_angle(target.yaw - robot.yaw);
    if (std::abs(error) > limits.yaw_tolerance) {
      return turnCommand(error, DirectStagingPhase::kTurnToHeading, limits);
    }
  }

  DirectStagingCommand arrived;
  arrived.next_phase = DirectStagingPhase::kArrived;
  return arrived;
}

double rampVelocity(double previous, double desired, double max_step)
{
  const bool slowing = std::abs(desired) <= std::abs(previous) && desired * previous >= 0.0;
  if (slowing) {
    return desired;
  }
  // 방향이 바뀌면 0 을 지나며 같은 가속으로 올린다
  return std::clamp(desired, previous - max_step, previous + max_step);
}

std::vector<Pose2d> sampleDirectStagingPath(
  const Pose2d & robot, const Pose2d & target, DirectStagingPhase phase, bool reverse, double xy_tolerance)
{
  std::vector<Pose2d> path;
  Pose2d pose = robot;
  auto rotate_to = [&](double yaw) {
      const double delta = angles::normalize_angle(yaw - pose.yaw);
      const int steps = static_cast<int>(std::ceil(std::abs(delta) / kSampleStepYaw));
      for (int i = 1; i <= steps; ++i) {
        path.push_back({pose.x, pose.y, angles::normalize_angle(pose.yaw + delta * i / steps)});
      }
      pose.yaw = yaw;
    };

  const bool moving = phase == DirectStagingPhase::kTurnToPath || phase == DirectStagingPhase::kDrive;
  if (moving && distanceBetween(robot, target) > xy_tolerance) {
    const double heading = pathHeading(robot, target, reverse);
    rotate_to(heading);
    const double length = distanceBetween(pose, target);
    const int steps = std::max(1, static_cast<int>(std::ceil(length / kSampleStepXy)));
    for (int i = 1; i <= steps; ++i) {
      const double ratio = static_cast<double>(i) / steps;
      path.push_back({pose.x + (target.x - pose.x) * ratio, pose.y + (target.y - pose.y) * ratio, heading});
    }
    pose.x = target.x;
    pose.y = target.y;
  }
  if (phase != DirectStagingPhase::kArrived) {
    rotate_to(target.yaw);
  }
  return path;
}

}  // namespace tetra_docking
