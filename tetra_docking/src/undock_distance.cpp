// 관제가 언도킹 목표 직전에 넣는 거리 <dock>.undock_staging_distance (m, 계산과 까닭은 undock_extension.hpp).
// 충전 도크와 작업대 도크가 같이 쓴다. 한 번 쓰면 지운다: 관제가 아닌 언도킹이 지난 도크의 거리로 물러나지 않게.
#include "tetra_docking/undock_distance.hpp"

#include <cmath>

#include "nav2_util/node_utils.hpp"
#include "tetra_docking/undock_extension.hpp"

namespace tetra_docking
{

void UndockDistance::configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  logger_ = node->get_logger();
  param_name_ = name + ".undock_staging_distance";
  nav2_util::declare_parameter_if_not_declared(node, param_name_, rclcpp::ParameterValue(0.0));
  handle_ = node->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) { return onParameters(params); });
}

rcl_interfaces::msg::SetParametersResult UndockDistance::onParameters(const std::vector<rclcpp::Parameter> & params)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & param : params) {
    // 도킹 서버와 모든 플러그인이 한 노드를 쓰므로 이 인스턴스의 이름만 본다
    if (param.get_name() != param_name_) {
      continue;
    }
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE || !validUndockStagingDistance(param.as_double())) {
      result.successful = false;
      result.reason = param_name_ + " must be a double between 0 and 2 m";
      return result;
    }
    requested_ = param.as_double();
  }
  return result;
}

void UndockDistance::extend(
  geometry_msgs::msg::PoseStamped & staging, const geometry_msgs::msg::Pose & origin, const geometry_msgs::msg::Pose & robot)
{
  const double requested = requested_.exchange(0.0);
  auto & target = staging.pose.position;
  if (extendUndockStaging(
      target.x, target.y, origin.position.x, origin.position.y, robot.position.x, robot.position.y, requested))
  {
    RCLCPP_INFO(logger_, "Undocking %.2f m to the approach point instead of the configured staging distance", requested);
  }
}

}  // namespace tetra_docking
