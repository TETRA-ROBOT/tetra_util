#pragma once

#include <vector>

namespace tetra_docking
{

/** 고정 프레임(odom)의 평면 자세 */
struct Pose2d
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

/** staging 직접 주행 단계: 경로 쪽으로 돌기 → 곧게 가기 → staging 방향으로 돌기 → 도착 */
enum class DirectStagingPhase
{
  kTurnToPath,
  kDrive,
  kTurnToHeading,
  kArrived,
};

struct DirectStagingLimits
{
  double linear_speed{0.15};   // 직진 최고 속도 (m/s)
  double angular_speed{0.4};   // 회전 최고 속도 (rad/s)
  double xy_tolerance{0.05};   // 이만큼 가까우면 자리에 온 것으로 본다 (m)
  double yaw_tolerance{0.1};   // staging 방향 허용 (rad)
};

struct DirectStagingCommand
{
  double linear{0.0};   // m/s, 후진이면 음수
  double angular{0.0};  // rad/s
  DirectStagingPhase next_phase{DirectStagingPhase::kTurnToPath};
};

// 목표가 로봇 뒤쪽이고 이 거리 안이면 반 바퀴 돌지 않고 후진한다. EDU 는 접근 지점(관제 docking_distance 0.5 m)이
// staging(0.75 m)보다 도크에 가까워 staging 이 로봇 바로 뒤에 잡힌다. 더 멀면 돌아서 앞으로 간다 (후방 센서가 없는 모델이 있다)
constexpr double kDirectStagingMaxReverse = 0.5;

/**
 * 직진 구간을 후진으로 갈지 정한다 (주행을 시작할 때 한 번, ROS 없이 계산만 한다)
 * @param xy_tolerance 이미 이만큼 가까우면 직진하지 않으므로 false
 */
bool shouldReverseToTarget(const Pose2d & robot, const Pose2d & target, double xy_tolerance);

/**
 * staging 직접 주행 한 주기 (ROS 없이 계산만 한다: test/test_direct_staging_plan.cpp).
 * 남은 각도·거리에 비례해 줄여 끝에서 넘치지 않게 하고, 직진 중에는 목표 쪽으로 방향을 계속 맞춘다
 * @param phase 지금 단계
 * @param reverse 직진 구간을 후진으로 가는가 (shouldReverseToTarget)
 * @returns 이번 주기에 낼 속도와 다음 주기의 단계. kArrived 면 속도는 0 이다
 */
DirectStagingCommand planDirectStagingStep(
  const Pose2d & robot, const Pose2d & target, DirectStagingPhase phase, bool reverse,
  const DirectStagingLimits & limits);

// 직접 주행 명령은 도킹 서버처럼 velocity_smoother 를 거치지 않고 바퀴로 간다 (cmd_vel_nav2). 출발할 때만 이 가속으로 올린다
// (EDU velocity_smoother max_accel 0.3 m/s^2 와 같은 크기)
constexpr double kDirectStagingLinearAccel = 0.3;
constexpr double kDirectStagingAngularAccel = 1.0;

/**
 * 속도를 늘릴 때만 한 주기 변화량을 max_step 으로 자른다. 줄이거나 멈추는 쪽은 바로 따른다 (장애물·도착 정지가 늦지 않게)
 * @param previous 지난 주기에 낸 속도
 * @param desired 이번 주기에 내고 싶은 속도
 * @param max_step 한 주기에 늘릴 수 있는 크기 (가속 x 주기)
 */
double rampVelocity(double previous, double desired, double max_step);

/**
 * 지금 단계부터 남은 경로(제자리 회전 → 직진 → 제자리 회전)의 자세들. local costmap 충돌 검사에 쓴다.
 * 지금 자세 자체는 넣지 않는다 (서 있는 자리는 이미 비어 있다)
 */
std::vector<Pose2d> sampleDirectStagingPath(
  const Pose2d & robot, const Pose2d & target, DirectStagingPhase phase, bool reverse, double xy_tolerance);

}  // namespace tetra_docking
