#pragma once

#include <string>
#include <memory>
#include <chrono>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/int32.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tetra_docking/marker_wall.hpp"
#include "tetra_docking/axis_follow.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

#include "opennav_docking/simple_non_charging_dock.hpp"
#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "interfaces/srv/conveyor_auto_movement.hpp"
#include "tetra_docking/pocket_detection.hpp"
#include "tetra_docking/detection_source.hpp"
#include "tetra_docking/line_dock_tracker.hpp"
#include "tetra_docking/bumper_contact_tracker.hpp"
#include "tetra_docking/direct_staging_plan.hpp"
#include "tetra_docking/pocket_align_plan.hpp"
#include "tetra_docking/marker_guide.hpp"
#include "tetra_docking/marker_dock_average.hpp"
#include "tetra_docking/undock_distance.hpp"
#include "nav2_costmap_2d/costmap_topic_collision_checker.hpp"

#include <array>
#include <optional>

#include <atomic>
#include <mutex>

namespace tetra_docking
{

class TetraLiftDock : public opennav_docking::SimpleNonChargingDock
{
public:
  TetraLiftDock();
  virtual ~TetraLiftDock() = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name, std::shared_ptr<tf2_ros::Buffer> tf) override;

  bool getRefinedPose(geometry_msgs::msg::PoseStamped & pose, std::string id) override;
  bool isDocked() override;
  geometry_msgs::msg::PoseStamped getStagingPose(
    const geometry_msgs::msg::Pose & pose, const std::string & frame) override;

protected:
  void conveyorSensorCallback(const std_msgs::msg::Int32::SharedPtr msg);
  bool executeLiftAction();

  // 범퍼 접촉 도킹 (src/lift_bumper.cpp): 작업대처럼 신호가 없는 도크는 범퍼 눌림을 도착으로 본다
  bool refineLiftPose(geometry_msgs::msg::PoseStamped & pose, const std::string & id);
  bool isDockedByBumper();
  void stopIfPressedEarly();
  BumperContactTracker bumper_contact_;
  // 관제가 언도킹 직전에 넣는 준비 지점까지 거리 (src/undock_distance.cpp)
  UndockDistance undock_distance_;
  std::atomic<bool> bumper_contact_logged_{false};

  // 검출 방식 (src/lift_detection.cpp). 충전 도크와 같은 detection_source 값·같은 판단(detection_source.hpp)이고
  // 관제가 작업대 위치마다 목표 직전에 넣는다. lidar 는 이 도크에서 ㄷ 자 포트(pocket_scan_topic)다
  void configureDetection(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter> & params);
  DetectionTopics detectionTopics() const;
  void setDetectionSource(DetectionSource source);
  DetectionSource detectionSource() const { return detection_source_.load(); }
  bool refineFromMarker(geometry_msgs::msg::PoseStamped & pose, const std::string & id);
  bool lookupMarkerDock(
    geometry_msgs::msg::PoseStamped & pose, const std::string & id, double & marker_distance, rclcpp::Time & marker_stamp);
  // 마커 입구 앞 정렬 (src/lift_marker_align.cpp, 계산 marker_dock_average.hpp): 서서 모은 마커 위치 평균 + 등록 방향으로
  // 축을 정하고 lidar 포트와 같은 입구 앞 정렬(alignBeforeEntry)로 곧게 선 뒤 그 도크 자세를 고정해 들어간다
  bool registeredYawIn(const std::string & frame, double & yaw);
  bool alignToMarker(
    const geometry_msgs::msg::PoseStamped & detected, bool seen, bool fresh, double marker_distance, const rclcpp::Time & now);
  void resetMarkerAlign(bool retry);
  bool markerAligning() const;
  void lockMarkerAverage(const geometry_msgs::msg::PoseStamped & detected, const rclcpp::Time & now);
  bool retryStagingHere(const geometry_msgs::msg::Pose & dock, const std::string & frame, geometry_msgs::msg::PoseStamped & out);
  // 도킹 영점 (src/lift_marker_offset.cpp): 관제 관리자 설정 '도킹 영점'을 충전 도크처럼 마커 도크 자세에 더한다 (옆·방향)
  void configureMarkerOffset(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  rcl_interfaces::msg::SetParametersResult onMarkerOffsetParameters(const std::vector<rclcpp::Parameter> & params);
  PocketPose applyMarkerOffset(const PocketPose & dock) const;
  std::atomic<double> marker_offset_y_{0.0};
  std::atomic<double> marker_offset_yaw_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr marker_offset_handle_;
  bool marker_align_enabled_{false};
  bool marker_registered_yaw_{false};
  double marker_registered_yaw_max_diff_{0.35};
  geometry_msgs::msg::PoseStamped registered_dock_;
  // 등록 방향을 고정 프레임으로 옮긴 값. 도킹 한 번 동안 처음 값을 쓴다 (AMCL 이 움직일 때마다 map→odom 을 고쳐 축이 돌았다)
  std::optional<double> registered_yaw_fixed_;
  std::string registered_yaw_frame_;
  // 뒤 벽으로 잰 방향 (src/lift_marker_wall.cpp). AMCL 방향 오차를 물려받는 등록 방향 대신 쓴다
  void configureMarkerWall(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  // 서서 잰 뒤 벽 방향과 다리 사이 가운데 (등록 자세 기준 wall.offset, center.lateral)
  bool measureWorkstation(
    const std::string & frame, const PocketPose & registered, WallHeading & wall, PocketCenter & center, bool quiet = false);
  // 고정한 마커 도크 자세를 들어가는 동안·언도킹 전에 벽·다리로 따라 옮긴다 (src/lift_marker_follow.cpp, axis_follow.hpp)
  bool followWorkstationAxis(const AxisFollowParams & params, const char * why);
  void resetAxisFollow();
  std::optional<double> follow_wall_gap_;
  rclcpp::Time follow_scan_stamp_{0, 0, RCL_ROS_TIME};
  double follow_lock_yaw_{0.0};
  int follow_updates_{0};
  // 고정한 다리 사이 가운데선에 도크 자세의 좌우를 맞춘다 (깊이·방향은 그대로)
  void snapToPocketAxis(geometry_msgs::msg::PoseStamped & pose) const;
  bool marker_wall_{false};
  WallHeadingParams marker_wall_params_;
  bool wall_yaw_locked_{false};
  // 잰 뒤 벽 가운데 (registered_yaw_frame_, yaw = 벽 법선). wall_yaw_locked_ 일 때만 쓴다
  PocketPose wall_point_fixed_;
  void logWallDistance(const char * what);
  bool marker_pocket_center_{false};
  PocketCenterParams marker_pocket_params_;
  bool pocket_center_locked_{false};
  // 다리 사이 가운데선 위의 한 점과 축 방향 (registered_yaw_frame_)
  PocketPose pocket_axis_fixed_;
  PocketPose registered_fixed_pose_;
  MarkerDockAverage marker_average_;
  rclcpp::Time marker_average_settle_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_marker_stamp_{0, 0, RCL_ROS_TIME};
  bool marker_locked_{false};
  // 언도킹을 고정한 작업대 축의 staging 으로 (src/lift_pocket_align.cpp)
  bool undockStagingOnAxis(
    const geometry_msgs::msg::Pose & pose, const std::string & frame, geometry_msgs::msg::PoseStamped & staging);
  bool isUndockRequest(const geometry_msgs::msg::Pose & pose, const std::string & frame);
  // 마커 마지막 구간 heading 우선 (src/lift_bumper.cpp, heading_priority.hpp)
  void configureMarkerHeadingPriority(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void shapeMarkerFinalApproach(geometry_msgs::msg::PoseStamped & pose);
  double marker_heading_priority_near_{0.0};
  double marker_heading_priority_far_{0.0};
  bool marker_retry_{false};
  // 마커 마지막 구간 (src/lift_marker_guide.cpp, 판단 marker_guide.hpp): 가까운 마커는 믿지 않고 전에 본 도크 자세로,
  // 다리·벽 사이에서는 라이다 양옆 여유로 가운데를 맞춘다
  void configureMarkerGuide(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void resetMarkerGuide();
  bool chooseMarkerDock(
    geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::PoseStamped & detected, bool seen, double marker_distance);
  void centerMarkerDock(geometry_msgs::msg::PoseStamped & pose);
  bool scanNeeded(DetectionSource source) const;
  MarkerGuideParams marker_guide_;
  bool marker_dock_valid_{false};
  geometry_msgs::msg::PoseStamped marker_dock_;
  std::optional<double> marker_shift_;
  rclcpp::Time last_marker_refine_{0, 0, RCL_ROS_TIME};
  bool refineFromLine(geometry_msgs::msg::PoseStamped & pose);
  void applyExternalDetection(
    geometry_msgs::msg::PoseStamped & pose, std::optional<double> yaw_override = std::nullopt, bool measured_axis = false) const;
  bool tag_tf_as_detection_{false};
  bool isDockedAtLine();
  std::atomic<DetectionSource> detection_source_{DetectionSource::kTag};
  std::string detection_param_name_;
  std::string param_prefix_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_handle_;
  // 카메라 마커 종류(AprilTag·ArUco·AR 태그)마다 프레임 접두어·번호 토픽·마지막 번호 (충전 도크 marker_sources.cpp 와 같은 이름)
  std::array<std::string, kMarkerKinds> marker_prefixes_;
  std::array<std::string, kMarkerKinds> marker_topics_;
  std::array<rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr, kMarkerKinds> marker_subs_;
  std::array<std::atomic<int>, kMarkerKinds> latest_marker_ids_;
  // 라이다 직선 (충전 도크와 같은 LineDockTracker). 놓치면 line_lost_timeout 동안 마지막 자세로 간다
  LineDockTracker line_tracker_;
  double line_lost_timeout_{1.0};
  double line_docking_threshold_{0.02};
  geometry_msgs::msg::PoseStamped line_last_;
  rclcpp::Time line_seen_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_line_refine_{0, 0, RCL_ROS_TIME};

  // 라이다 포트(ㄷ 자) 모드 (src/lift_pocket.cpp). detection_source: lidar 면 태그 대신 스캔으로 포트 다리를 찾아 들어간다
  void configurePocket(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void setPocketActive(bool active);
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  bool refineFromPocket(geometry_msgs::msg::PoseStamped & pose);
  bool updatePocketFromScan(const PocketPose & robot_in_fixed, const PocketPose & prior_in_fixed);
  void checkPocketClearance(const std::vector<Point2> & points_in_base, const PocketPose & robot_in_pocket);
  // 다리 사이에서 막히면 서서 기다리기 (src/lift_pocket_wait.cpp, 판단 pocket_block_wait.hpp)
  bool scanPointsInBase(const sensor_msgs::msg::LaserScan & scan, std::vector<Point2> & points);
  SideClearance pocketClearance(const std::vector<Point2> & points_in_base) const;
  bool pocketClear(const SideClearance & clearance) const;
  void waitForPocketClear(const std::vector<Point2> & points_in_base, SideClearance clearance);
  void checkPocketScanFresh(const PocketPose & robot_in_pocket, const rclcpp::Time & now);
  bool lookupPose2d(const std::string & target, const std::string & source, PocketPose & out);
  bool isDockedInPocket();
  bool standingInPocket();
  // 관제가 "이 작업대 안에 서 있다"고 알려 준 언도킹 (src/lift_pocket_stand.cpp, <dock>.assume_docked).
  // 관제·도킹 서버가 재시작해 도킹 기억이 없어도 UndockRobot 으로 곧게 후진하게 한다
  bool standingByRequest();
  std::atomic<bool> assume_docked_{false};
  std::mutex assume_mutex_;
  bool assume_origin_valid_{false};
  PocketPose assume_origin_;
  std::chrono::steady_clock::time_point assume_set_at_{};
  std::chrono::steady_clock::time_point assume_started_at_{};

  std::string scan_topic_;
  std::string pocket_frame_;
  PocketParams pocket_params_;
  RectFootprint footprint_;
  double insert_depth_{0.5};
  double min_side_clearance_{0.03};
  double min_front_clearance_{0.05};
  double entry_margin_{0.03};
  double entry_lookahead_{0.03};
  double pocket_lost_timeout_{2.0};
  // 다리 사이에서 새 스캔이 이보다 오래 없으면 멈춘다 (s)
  double pocket_scan_timeout_{0.3};
  double pocket_filter_coef_{0.3};
  double pocket_blocked_timeout_{10.0};
  double clearance_side_reach_{0.25};
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr stop_pub_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  // 시각이 바뀐 새 스캔을 마지막으로 받은 노드 시각 (scan_mutex_). 같은 스캔을 다시 내는 드라이버도 끊긴 것으로 본다
  rclcpp::Time latest_scan_received_{0, 0, RCL_ROS_TIME};
  rclcpp::Time used_scan_stamp_{0, 0, RCL_ROS_TIME};
  // 포트 입구 자세 (pocket_frame_, 보통 odom). 다리가 잠깐 가려져도 이 값으로 들어간다
  bool pocket_valid_{false};
  PocketPose pocket_in_fixed_;
  rclcpp::Time pocket_seen_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_pocket_refine_{0, 0, RCL_ROS_TIME};
  // 스캔에서 포트를 찾은 횟수. 정렬 뒤 멈춰서 새 검출이 쌓였는지 본다
  int pocket_detections_{0};

  // 입구 앞 정렬 (src/lift_pocket_align.cpp, 계산 pocket_align_plan.cpp): 초기 인식 동안 포트 축 위 입구 앞 자리로 먼저 곧게 선다
  enum class PocketAlignStage { kIdle, kSettling, kDriving, kDone };
  struct PocketAlign
  {
    bool enabled{false};
    PocketAlignParams params;
    DirectStagingLimits limits;
    double settle_time{0.6};
    int settle_detections{5};
    int max_attempts{3};
    double timeout{35.0};
    PocketAlignStage stage{PocketAlignStage::kIdle};
    // 도킹 서버의 재시도는 초기 인식 없이 바로 접근해 getRefinedPose 가 false 면 904 로 끝난다. 그때는 정렬하지 않는다
    bool skip_next_session{false};
    PocketPose target_in_pocket;
    DirectStagingPhase phase{DirectStagingPhase::kTurnToPath};
    bool reverse{false};
    int attempts{0};
    int detections_at_settle{0};
    double linear{0.0};
    double angular{0.0};
    rclcpp::Time started{0, 0, RCL_ROS_TIME};
    rclcpp::Time settle_started{0, 0, RCL_ROS_TIME};
    rclcpp::Time commanded{0, 0, RCL_ROS_TIME};
    // 주행이 나아가지 않으면 stall_time 뒤 서서 다시 잰다 (pocket_align_plan.hpp alignProgressed)
    double stall_time{2.0};
    PocketPose progress_pose;
    rclcpp::Time progress_at{0, 0, RCL_ROS_TIME};
    rclcpp::Time drive_logged{0, 0, RCL_ROS_TIME};
  };
  void configurePocketAlign(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void resetPocketAlign(bool enabled);
  bool alignBeforeEntry(const PocketPose & robot_in_fixed, const rclcpp::Time & now);
  bool settleAndPlanAlign(const PocketPose & robot_in_pocket, const rclcpp::Time & now);
  bool driveAlign(const PocketPose & robot_in_fixed, const rclcpp::Time & now);
  bool isAlignPathClear(const Pose2d & robot, const Pose2d & target);
  void publishAlignCommand(double linear, double angular, const rclcpp::Time & now);
  [[noreturn]] void failAlign(const std::string & reason);
  PocketAlign pocket_align_;
  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> align_costmap_sub_;
  std::unique_ptr<nav2_costmap_2d::FootprintSubscriber> align_footprint_sub_;
  std::unique_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> align_collision_checker_;

  // Subscribers
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr conveyor_sensor_sub_;

  // 리프트는 전원 보드 CN 명령(conveyor_auto_move_cmd)으로 움직인다.
  // 예전에는 turn_on_cmd(LT)를 불렀는데, LT 는 LED 채널 명령이라 리프트는 움직이지 않고 LED 색만 바뀌었다
  rclcpp::Client<interfaces::srv::ConveyorAutoMovement>::SharedPtr lift_client_;

  // Parameters
  std::string marker_family_;
  std::string camera_frame_;
  int lift_action_mode_; // 보드 CN 코드. 1 = 싣기(올림), 0 = 내리기(내림). H 는 2 = 최대 높이. 음수면 보내지 않는다 (관제가 장치를 움직임)
  bool lift_executed_;
  int current_conveyor_sensor_;
};

}  // namespace tetra_docking
