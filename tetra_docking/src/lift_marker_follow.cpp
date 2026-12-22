// 마커 작업대 도킹: 고정한 도크 자세를 들어가는 동안 뒤 벽·다리로 따라 옮기고, 언도킹 전에 서서 다시 잰다 (계산 axis_follow.hpp).
//
// 실기 H 2026-12-22 17:00: 입구 앞에서 잰 축으로 odom 상 곧게 들어갔지만 실제로는 7 도 돌아 섰다(다리 -7 도, AMCL +8 도).
// IMU 가 느린 회전(약 0.3 도/s)을 영점으로 흡수해 EKF 가 놓쳤고, 언도킹도 같은 odom 축으로 나와 또 비뚤었다.
// 스캔으로 잰 벽·다리는 지금 odom 에서의 실제 작업대라, 그쪽으로 도크 자세를 옮기면 odom 방향이 틀어져도 작업대에 맞춰 들어간다.
#include "tetra_docking/tetra_lift_dock.hpp"

#include "angles/angles.h"

namespace tetra_docking
{

void TetraLiftDock::resetAxisFollow()
{
  follow_wall_gap_.reset();
  follow_scan_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  follow_updates_ = 0;
}

// 새 스캔이 있으면 marker_dock_ 기준으로 벽·다리를 재 옮긴다. 옮겼으면 true
bool TetraLiftDock::followWorkstationAxis(const AxisFollowParams & params, const char * why)
{
  if (!marker_wall_ || !pocket_center_locked_ || !marker_locked_ || !marker_dock_valid_ ||
    marker_dock_.header.frame_id != registered_yaw_frame_ || markerAligning())
  {
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    if (!latest_scan_ || rclcpp::Time(latest_scan_->header.stamp) == follow_scan_stamp_) {
      return false;
    }
    follow_scan_stamp_ = rclcpp::Time(latest_scan_->header.stamp);
  }
  const PocketPose dock{
    marker_dock_.pose.position.x, marker_dock_.pose.position.y, tf2::getYaw(marker_dock_.pose.orientation)};
  WallHeading wall;
  PocketCenter center;
  if (!measureWorkstation(marker_dock_.header.frame_id, dock, wall, center, true)) {
    return false;
  }
  if (!follow_wall_gap_) {
    // 고정한 뒤 처음 잰 벽까지 깊이를 유지한다 (깊이는 마커가 정했다)
    follow_wall_gap_ = wallDepth(wall);
  }
  const AxisCorrection c = axisCorrection(wall, center, *follow_wall_gap_, params);
  if (!c.accepted) {
    RCLCPP_INFO_THROTTLE(
      node_->get_logger(), *node_->get_clock(), 2000,
      "Lift dock: workstation wall %.1f deg / legs %+.3f m / depth %+.3f m off the dock axis (%s); not following that scan",
      angles::to_degrees(wall.offset), center.found ? center.lateral : 0.0, wallDepth(wall) - *follow_wall_gap_, why);
    return false;
  }
  const PocketPose moved = applyAxisCorrection(dock, c);
  marker_dock_.pose.position.x = moved.x;
  marker_dock_.pose.position.y = moved.y;
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, moved.yaw);
  marker_dock_.pose.orientation = tf2::toMsg(q);
  pocket_axis_fixed_ = moved;
  registered_yaw_fixed_ = moved.yaw;
  wall_point_fixed_ = composePose(dock, PocketPose{wall.middle.x, wall.middle.y, wall.offset});
  ++follow_updates_;
  const double turned = angles::shortest_angular_distance(follow_lock_yaw_, moved.yaw);
  RCLCPP_INFO_THROTTLE(
    node_->get_logger(), *node_->get_clock(), 1000,
    "Lift dock: following the workstation wall/legs (%s): this scan %.2f deg, %+.3f m side, %+.3f m depth%s; "
    "axis turned %.1f deg since the lock (%d updates)",
    why, angles::to_degrees(wall.offset), center.found ? center.lateral : 0.0, wallDepth(wall) - *follow_wall_gap_,
    center.found ? "" : " (legs not seen)", angles::to_degrees(turned), follow_updates_);
  return true;
}

}  // namespace tetra_docking
