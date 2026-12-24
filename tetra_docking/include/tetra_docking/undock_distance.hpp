#ifndef TETRA_DOCKING__UNDOCK_DISTANCE_HPP_
#define TETRA_DOCKING__UNDOCK_DISTANCE_HPP_

#include <atomic>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace tetra_docking
{

/** 관제가 넣은 언도킹 거리를 들고 있다가 다음 언도킹 staging 에 한 번 쓴다 (src/undock_distance.cpp) */
class UndockDistance
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  /**
   * @param staging YAML 거리로 구한 언도킹 staging. 관제가 더 먼 거리를 넣었으면 그 자리로 바꾼다
   * @param origin staging 을 구한 도크 자세
   * @param robot 지금 로봇 자세
   */
  void extend(
    geometry_msgs::msg::PoseStamped & staging, const geometry_msgs::msg::Pose & origin, const geometry_msgs::msg::Pose & robot);
  /** 도킹을 시작하면 남은 값을 버린다 */
  void clear() {requested_ = 0.0;}

private:
  rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter> & params);

  std::string param_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("tetra_docking")};
  // 파라미터 콜백 스레드와 도킹 액션 스레드가 같이 쓴다
  std::atomic<double> requested_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr handle_;
};

}  // namespace tetra_docking

#endif  // TETRA_DOCKING__UNDOCK_DISTANCE_HPP_
