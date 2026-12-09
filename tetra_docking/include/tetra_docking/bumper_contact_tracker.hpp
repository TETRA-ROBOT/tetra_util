// 범퍼 접촉 도킹 (bumper_as_contact) 의 ROS 쪽: 파라미터, 범퍼 구독, 도크 기준 자세, TF 로 판단.
// 충전 도크(TetraChargingDock)와 작업대 도크(TetraLiftDock)가 하나씩 갖는다. 판단 자체는 bumper_contact.hpp (순수).
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tf2_ros/buffer.h"
#include "tetra_docking/bumper_contact.hpp"

namespace tetra_docking
{

class BumperContactTracker
{
public:
  /**
   * <name>.bumper_as_contact 등을 선언하고 bumper_topic 이 있으면 구독한다.
   * bumper_topic·bumper_mask 는 충전 도크의 bumper_guard 와 같은 파라미터를 쓴다 (없으면 여기서 선언)
   */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
    std::shared_ptr<tf2_ros::Buffer> tf, const std::string & base_frame);

  /** 관제가 도킹 위치마다 목표 직전에 SetParameters 로 켠다/끈다 */
  bool enabled() const;
  /** 범퍼 토픽이 있어 이 기능을 쓸 수 있는가 */
  bool available() const { return !bumper_topic_.empty(); }
  int mask() const { return monitor_.mask(); }
  const BumperMonitor & monitor() const { return monitor_; }

  /** 접근 중 매 주기 도크 자세를 남긴다 (getRefinedPose 가 돌려준 값, 도크 자세 프레임) */
  void rememberReference(const geometry_msgs::msg::PoseStamped & pose);

  /** @returns 지금 판단. 기준 자세가 없거나 TF 를 못 읽으면 kKeepApproaching */
  BumperContactDecision evaluate();

  /** @returns 마지막 evaluate 의 도크 축 위치 (로그용) */
  DockAxisOffset lastAxis() const { return last_axis_; }
  const BumperContactParams & params() const { return params_; }

private:
  rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter> & params);
  bool approaching(const rclcpp::Time & now) const;

  rclcpp::Logger logger_{rclcpp::get_logger("bumper_contact")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string base_frame_;
  std::string prefix_;
  std::string bumper_topic_;
  BumperContactParams params_;
  BumperMonitor monitor_;
  std::atomic<bool> enabled_{false};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_handle_;

  std::mutex reference_mutex_;
  geometry_msgs::msg::PoseStamped reference_;
  rclcpp::Time reference_time_{0, 0, RCL_ROS_TIME};
  DockAxisOffset last_axis_;
};

}  // namespace tetra_docking
