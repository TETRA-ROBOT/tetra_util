#pragma once

// 라이다 직선 도킹(detection_source: lidar_line)의 ROS 쪽: 스캔 구독, 파라미터, 선분 찾기·평활 (src/line_dock_tracker.cpp).
// 충전 도크(TetraChargingDock)와 작업대 도크(TetraLiftDock)가 같은 이 클래스를 쓴다. 계산은 line_dock.cpp (순수, 테스트).
// 놓쳤을 때 어떻게 할지(blind approach 등)는 쓰는 플러그인이 정한다.

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tetra_docking/line_dock.hpp"

namespace tetra_docking
{

class LineDockTracker
{
public:
  struct Settings
  {
    LineExtractionParams extraction;
    LineDockOffset offset;
    double max_range{3.0};
    double match_distance{0.5};
    double match_yaw{0.6};
    double filter_coef{0.3};
    double undock_tolerance{0.2};
  };

  /** <name>.line_* 파라미터를 선언하고 읽는다. 후진 도킹은 도킹 서버의 dock_backwards 를 따른다 */
  void configure(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name,
    std::shared_ptr<tf2_ros::Buffer> tf);

  /** 비어 있으면 이 인스턴스는 직선 도킹을 쓸 수 없다 */
  const std::string & scanTopic() const { return scan_topic_; }

  /** 직선 모드일 때만 스캔을 구독한다 (평소에는 받지 않는다) */
  void setActive(bool active);

  /**
   * 실행 중 바꿀 수 있는 값(line_dock_distance/_lateral/_yaw, line_min_length, line_max_length)만 본다. 다른 이름은 지나간다
   * @returns 거부 이유. 받아들였으면 빈 문자열 (모두 받아들일 때만 한 번에 바꾼다)
   */
  std::string applyParameters(const std::vector<rclcpp::Parameter> & params);

  /** 새 도킹: 지난 평활 값을 버린다 */
  void resetSession();

  /**
   * 최신 스캔에서 reference 에 가장 가까운 도크 자세를 reference 프레임으로 구한다
   * @param max_age 스캔이 이보다 오래면 쓰지 않는다 (s)
   */
  bool detect(
    const geometry_msgs::msg::PoseStamped & reference, double max_distance, double max_yaw, double max_age,
    geometry_msgs::msg::PoseStamped & dock);

  /**
   * 한 주기: 지난 평활 값(없으면 pose = 등록된 도크 자세) 가까이에서 찾고 평활해 pose 에 쓴다
   * @returns 못 찾았으면 false (pose 는 그대로)
   */
  bool track(geometry_msgs::msg::PoseStamped & pose, double max_age);

  /** 언도킹 판단: 지금 스캔의 도크 자세가 로봇 자리(base_frame 원점) 가까이면 붙어 있다. 첫 스캔을 최대 1 s 기다린다 */
  bool dockAhead(const std::string & base_frame, double max_age);

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

  std::string prefix_;
  std::string scan_topic_;
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("tetra_docking.line")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::mutex mutex_;
  Settings settings_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  // 이번 도킹에서 평활한 도크 자세 (reference 프레임). 프레임이 비면 아직 없음
  geometry_msgs::msg::PoseStamped filtered_;
};

}  // namespace tetra_docking
