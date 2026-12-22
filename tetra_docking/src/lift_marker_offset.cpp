// 작업대 카메라 마커 도킹의 도킹 영점 (TetraLiftDock, detection_source: tag | aruco | ar_track_alvar)
//
// RealSense 컬러 영상은 로봇 가운데에서 옆으로 치우쳐 있어, 마커 기준으로 정확히 들어가면 로봇이 도크 가운데에서 비낀다.
// 충전 도크는 관제 관리자 설정 '도킹 영점'(dock_offset_x/_y/_yaw, src/dock_offset.cpp)으로 맞추고 있었지만 작업대 도크에는
// 들어가지 않았다 (실기 H 2026-12-22: 영점 y +40 mm, 작업대 마커 축이 등록 축에서 오른쪽으로 잡혀 정렬이 다리 쪽으로 몰았다).
// 관제가 충전 도크와 같은 값을 목표 직전에 이 도크에도 넣는다 (TetraSingleManagement dock-offset.ts).
// 좌표는 도킹을 마친 로봇 기준이다: y + 로봇 왼쪽, yaw + 반시계. x(깊이)는 쓰지 않는다: 작업대 깊이는 범퍼·포트 깊이가 정한다.
// 라이다 방식(포트·직선)은 카메라를 쓰지 않으므로 적용하지 않는다 (applyExternalDetection 은 마커 방식에서만 불린다).
#include <cmath>

#include "tetra_docking/tetra_lift_dock.hpp"

#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

namespace
{
// 충전 도크 영점과 같은 범위 (dock_offset.cpp). 관제가 같은 값을 보내므로 같은 기준으로 받는다
constexpr double kMaxOffsetMeters = 0.10;
constexpr double kMaxOffsetYawRad = 10.0 * M_PI / 180.0;
}  // namespace

void TetraLiftDock::configureMarkerOffset(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  for (const char * axis : {"x", "y", "yaw"}) {
    nav2_util::declare_parameter_if_not_declared(node, name + ".dock_offset_" + axis, rclcpp::ParameterValue(0.0));
  }
  marker_offset_y_ = node->get_parameter(name + ".dock_offset_y").as_double();
  marker_offset_yaw_ = node->get_parameter(name + ".dock_offset_yaw").as_double();
  marker_offset_handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onMarkerOffsetParameters(params); });
}

rcl_interfaces::msg::SetParametersResult TetraLiftDock::onMarkerOffsetParameters(const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  const std::string prefix = param_prefix_ + "dock_offset_";
  for (const auto & param : params) {
    const std::string & full = param.get_name();
    if (full.rfind(prefix, 0) != 0) {
      continue;
    }
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      result.successful = false;
      result.reason = full + " must be a double";
      return result;
    }
    const double value = param.as_double();
    const bool is_yaw = full == prefix + "yaw";
    if (!std::isfinite(value) || std::abs(value) > (is_yaw ? kMaxOffsetYawRad : kMaxOffsetMeters)) {
      result.successful = false;
      result.reason = full + " out of range";
      return result;
    }
  }
  // 모두 유효할 때만 반영한다 (일부만 바뀐 영점으로 도킹하지 않게)
  for (const auto & param : params) {
    if (param.get_name() == prefix + "y") {
      marker_offset_y_ = param.as_double();
      RCLCPP_INFO(node_->get_logger(), "Lift dock: marker dock zero-point y %.3f m", param.as_double());
    } else if (param.get_name() == prefix + "yaw") {
      marker_offset_yaw_ = param.as_double();
    }
  }
  return result;
}

PocketPose TetraLiftDock::applyMarkerOffset(const PocketPose & dock) const
{
  return composePose(dock, PocketPose{0.0, marker_offset_y_.load(), marker_offset_yaw_.load()});
}

}  // namespace tetra_docking
