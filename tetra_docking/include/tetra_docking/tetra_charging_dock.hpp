#pragma once

#include "geometry_msgs/msg/twist.hpp"
#include <array>
#include <string>
#include <memory>
#include <chrono>
#include <mutex>
#include <atomic>
#include <cstdint>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/int32.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

#include "opennav_docking/simple_charging_dock.hpp"
#include "apriltag_msgs/msg/april_tag_detection_array.hpp"
#include "interfaces/srv/toggle_on.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav2_costmap_2d/costmap_topic_collision_checker.hpp"
#include "tetra_docking/tag_view.hpp"
#include "tetra_docking/tag_search_plan.hpp"
#include "tetra_docking/direct_staging_plan.hpp"
#include "tetra_docking/tag_select.hpp"
#include "tetra_docking/detection_source.hpp"
#include "tetra_docking/line_dock.hpp"
#include "tetra_docking/line_dock_tracker.hpp"
#include "tetra_docking/bumper_contact_tracker.hpp"
#include "tetra_docking/contact_settle.hpp"
#include "tetra_docking/contact_hold.hpp"
#include "tetra_docking/contact_memory.hpp"
#include "tetra_docking/undock_distance.hpp"

namespace tetra_docking
{

class TetraChargingDock : public opennav_docking::SimpleChargingDock
{
public:
  TetraChargingDock();
  virtual ~TetraChargingDock() = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name, std::shared_ptr<tf2_ros::Buffer> tf) override;

  bool getRefinedPose(geometry_msgs::msg::PoseStamped & pose, std::string id) override;
  geometry_msgs::msg::PoseStamped getStagingPose(
    const geometry_msgs::msg::Pose & pose, const std::string & frame) override;
  bool isDocked() override;
  bool isCharging() override;
  bool disableCharging() override;
  bool hasStoppedCharging() override;

protected:
  void dockingStatusCallback(const std_msgs::msg::Int32::SharedPtr msg);
  // 카메라 마커 종류(AprilTag·ArUco·AR 태그)마다 프레임 접두어·번호 토픽 (marker_sources.cpp)
  void configureMarkerSources(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void recordMarkerIds(std::size_t kind, const apriltag_msgs::msg::AprilTagDetectionArray & msg);
  /** 지금 검출 방식의 마커 프레임 접두어 (예전에는 늘 marker_family_ "tag36h11:") */
  const std::string & markerPrefix() const;
  /** 지금 검출 방식의 최근 보인 마커 번호 */
  RecentTagIds & activeRecentMarkers();
  /** 지금 검출 방식의 마커 한 변 (m). staging 의 영상 투영에 쓴다 */
  double activeMarkerSize() const;
  DetectionSource detectionSource() const { return detection_source_.load(); }
  // 이번 도킹에 쓸 태그 (tag_select.cpp, tag_dock_estimate.cpp). 비어 있으면 고를 태그가 없다
  std::string dockTagFrame(const std::string & id, const geometry_msgs::msg::PoseStamped & reference);
  int closestVisibleTag(const geometry_msgs::msg::PoseStamped & reference);
  void updateDetectionFromTagTf(const std::string & tag_frame);
  // 접근 중 도크 자세 (refined_pose.cpp)
  bool refineFromTagDetection(geometry_msgs::msg::PoseStamped & pose, const std::string & id);
  bool approachDetectedDock(geometry_msgs::msg::PoseStamped & pose, const std::string & id);
  bool getBlindApproachPose(geometry_msgs::msg::PoseStamped & pose);
  // 관제가 목표마다 넣는 접근 설정 (approach_options.cpp): 태그를 놓쳐도 계속 진입(lost_tag_continue),
  // 접점 신호가 올 때까지 밀어 넣기(push_until_contact)
  void configureApproachOptions(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  rcl_interfaces::msg::SetParametersResult onApproachOptionParameters(const std::vector<rclcpp::Parameter> & params);
  bool isPushingForContact() const;
  bool isPushLimitReached();
  bool dockAxisOffset(double & depth, double & lateral);
  // 접근 → 접점 기다림(isCharging) 으로 이어지는 마지막 시각 (재시도 판단, tag_staging.cpp isRetryingApproach)
  void noteApproachActivity(bool start);
  bool isTagCloseAhead();

  // 라이다 도킹 마커(스테이션의 V 자 홈) 모드 (src/lidar_detection.cpp, detection_source: lidar)
  void configureLidarDetection(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  rcl_interfaces::msg::SetParametersResult onDetectionSourceParameter(const std::vector<rclcpp::Parameter> & params);
  /** @returns 이 인스턴스에서 그 방식을 쓸 수 없으면 이유, 쓸 수 있으면 빈 문자열 */
  std::string detectionSourceUnavailable(DetectionSource source) const;
  DetectionTopics detectionTopics() const;
  void setDetectionSource(DetectionSource source);
  void lidarDetectionCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  bool refineFromLidarDetection(geometry_msgs::msg::PoseStamped & pose, const std::string & id);
  bool isLidarMarkerCloseAhead();
  std::atomic<DetectionSource> detection_source_{DetectionSource::kTag};
  std::string lidar_param_name_;
  std::string lidar_detection_topic_;
  std::string lidar_marker_frame_{"odom"};
  double undock_lidar_distance_{0.0};
  double lidar_marker_memory_{600.0};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr lidar_detection_sub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr lidar_param_handle_;
  std::mutex lidar_mutex_;
  geometry_msgs::msg::PoseStamped latest_lidar_detection_;
  geometry_msgs::msg::PoseStamped lidar_marker_in_fixed_;
  rclcpp::Time lidar_marker_time_{0, 0, RCL_ROS_TIME};

  // 라이다 직선 도킹 (src/line_detection.cpp, detection_source: lidar_line). 스캔·선분 찾기는 작업대 도크와 같은 LineDockTracker
  void configureLineDetection(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  rcl_interfaces::msg::SetParametersResult onLineParameters(const std::vector<rclcpp::Parameter> & params);
  bool refineFromLineDetection(geometry_msgs::msg::PoseStamped & pose, const std::string & id);
  bool isLineDockAhead();
  std::string line_param_prefix_;
  LineDockTracker line_tracker_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr line_param_handle_;

  // 태그 정렬 staging (tag_staging.cpp), 태그 검출로 도크 자세 추정 (tag_dock_estimate.cpp)
  struct TagDockEstimate
  {
    DockSample dock;
    double tag_height{0.0};
    size_t samples{0};
  };
  void configureTagStaging(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  bool isUndockRequest(const geometry_msgs::msg::Pose & pose, const std::string & frame);
  bool estimateDockFromTag(const std::string & frame, const std::string & tag_frame, TagDockEstimate & estimate);
  bool collectTagSample(
    const std::string & frame, const std::string & tag_frame, rclcpp::Time & last_stamp,
    std::vector<DockSample> & samples, double & height_sum);
  bool isTagUsableForStaging(const geometry_msgs::msg::Transform & camera_to_tag) const;
  DockSample dockSampleFromTag(const geometry_msgs::msg::Transform & fixed_to_tag) const;
  double stagingDistanceFor(const TagDockEstimate & estimate);
  bool robotOnApproachLine(
    const DockSample & dock, const std::string & frame, double staging_distance,
    geometry_msgs::msg::PoseStamped & robot_pose);
  bool isRetryingApproach();

  // 태그 staging 직접 주행 (direct_staging.cpp): Nav2(map, AMCL) 대신 플러그인이 odom 에서 staging 까지 몬다
  struct DirectStaging
  {
    // 설정 (tag_staging_direct*)
    bool enabled{false};
    double linear_speed{0.15};
    double angular_speed{0.4};
    double timeout{20.0};
    double max_distance{1.0};
    std::string frame{"odom"};
    // 진행 중인 주행. getStagingPose 가 시작하고 getRefinedPose 가 매 주기 몬다
    bool active{false};
    bool reverse{false};
    Pose2d target;
    DirectStagingPhase phase{DirectStagingPhase::kTurnToPath};
    rclcpp::Time started{0, 0, RCL_ROS_TIME};
    rclcpp::Time arrived{0, 0, RCL_ROS_TIME};
    // 지난 주기에 낸 속도 (출발 가속 제한)
    double linear{0.0};
    double angular{0.0};
    rclcpp::Time commanded{0, 0, RCL_ROS_TIME};
  };
  void configureDirectStaging(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  bool beginDirectStaging(
    const geometry_msgs::msg::PoseStamped & staging, geometry_msgs::msg::PoseStamped & robot_pose);
  bool driveDirectStaging();
  bool settleAtDirectStaging(const rclcpp::Time & now, const Pose2d & robot);
  bool lookupDirectStagingPose(Pose2d & pose);
  bool isDirectStagingPathClear(const Pose2d & robot, DirectStagingPhase phase);
  DirectStagingLimits directStagingLimits() const;
  void publishDirectStagingCommand(double linear, double angular);
  DirectStaging direct_staging_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr direct_staging_cmd_pub_;
  std::unique_ptr<nav2_costmap_2d::CostmapSubscriber> direct_costmap_sub_;
  std::unique_ptr<nav2_costmap_2d::FootprintSubscriber> direct_footprint_sub_;
  std::unique_ptr<nav2_costmap_2d::CostmapTopicCollisionChecker> direct_collision_checker_;

  // 마지막 getRefinedPose 시각. 도킹 서버는 접근이 실패하면 곧바로 getStagingPose 로 staging 에 되돌아가므로
  // 이게 방금이면 그 호출은 재시도다
  rclcpp::Time last_refine_time_{0, 0, RCL_ROS_TIME};
  // 같은 시각을 접점 콜백 스레드에서도 읽으므로 원자 값으로 따로 둔다 (contact_stop.cpp)
  std::atomic<int64_t> last_refine_ns_{0};

  // 접점 정지 (contact_stop.cpp)
  void configureContactStop(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node);
  bool isApproachCoasting() const;
  void stopOnContact();
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr contact_stop_pub_;
  std::atomic<bool> contact_stop_logged_{false};

  // 접근 한 주기의 도크 자세 (refined_pose.cpp). getRefinedPose(bumper_contact.cpp)가 감싸 범퍼 접촉 기준 자세를 남긴다
  bool refineDockPose(geometry_msgs::msg::PoseStamped & pose, const std::string & id);

  // 범퍼 접촉 도킹 (bumper_contact.cpp, 판단은 bumper_contact.hpp): 충전 신호가 없는 도크는 범퍼 눌림을 도착으로 본다
  bool isDockedByBumper();
  BumperContactTracker bumper_contact_;
  // 관제가 언도킹 직전에 넣는 준비 지점까지 거리 (src/undock_distance.cpp)
  UndockDistance undock_distance_;
  std::atomic<bool> bumper_contact_logged_{false};

  // 접점 뒤 범퍼 풀기 (contact_settle.cpp, 상태 기계는 contact_settle_plan.cpp)
  void configureContactSettle(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  bool settleAfterContact();
  bool lookupSettlePose(double & x, double & y, double & yaw);
  void publishSettleSpeed(double linear);
  bool contact_backoff_{false};
  std::string settle_frame_{"odom"};
  double settle_sign_{-1.0};
  ContactSettle settle_;
  int64_t settle_refine_ns_{0};
  int64_t settle_start_ns_{0};
  int64_t settle_last_step_ns_{0};
  double settle_x0_{0.0};
  double settle_y0_{0.0};
  double settle_yaw0_{0.0};
  double settle_travel_{0.0};
  // 물러나는 동안 접점 콜백(contact_stop.cpp)이 0 을 내 명령을 덮지 않게 한다
  std::atomic<bool> settle_active_{false};

  // 접점이 정한 시간 동안 이어져야 도킹 성공으로 끝내기 (contact_hold.cpp, 계산은 contact_hold.hpp)
  void configureContactHold(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  bool isContactHeld();
  ContactHold contact_hold_;

  // 접점이 붙었다 끊기면 천천히 다시 앉히기 (contact_reseat.cpp)
  void configureContactReseat(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void resetContactReseat();
  void noteFirstContact();
  void forgetLastDockingContact();
  ContactMemory contact_memory_;
  void reseatAfterContactLoss();
  void stopReseat(const char * why);
  bool contact_reseat_{true};
  double reseat_speed_{0.015};
  double reseat_max_{0.03};
  double reseat_sign_{1.0};
  // Jazzy 1.3.10 후진 도킹 제어 목표·언도킹 staging 보정 (backward_projection.hpp). 서버 dock_backwards 이고 설치된 판이 1.3.12 앞이거나 <plugin>.jazzy_backward_fix 가 true 면 켬
  bool jazzy_backward_fix_{false};
  int64_t reseat_refine_ns_{0};
  int64_t reseat_last_step_ns_{0};
  double reseat_x0_{0.0};
  double reseat_y0_{0.0};
  double reseat_yaw0_{0.0};
  bool reseat_moving_{false};
  bool reseat_logged_{false};

  // 계속 진입 중 마커를 놓쳤을 때 서서 다시 보기·천천히 들어가기 (lost_tag_recover.cpp). 도킹 액션 스레드에서만 쓴다
  bool isTagDetectionFresh() const;
  bool lastDockAxisOffset(double & depth, double & lateral);
  void resetLostTagRecovery();
  bool pauseForLostTag(const std::string & tag_frame);
  void creepTowardLastDock(geometry_msgs::msg::PoseStamped & pose);
  int lost_tag_pauses_{0};
  int64_t lost_tag_paused_for_ns_{-1};

  // 범퍼 정지 (bumper_guard.cpp)
  void configureBumperGuard(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void bumperCallback(const std_msgs::msg::Int32::SharedPtr msg);
  void stopIfBumperPressed();
  void stopUndockIfBumperPressed();

  // 도킹 영점 (dock_offset.cpp)
  void configureDockOffset(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  rcl_interfaces::msg::SetParametersResult onDockOffsetParameters(const std::vector<rclcpp::Parameter> & params);
  DockSample applyDockOffset(const DockSample & dock) const;
  void applyDockOffset(geometry_msgs::msg::PoseStamped & pose) const;
  bool isDockDepthReached();

  // 태그 탐색 (tag_search.cpp)
  void configureTagSearch(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void resetTagSearch();
  bool searchForTag();
  bool standToLook(double offset, bool at_turn_point);
  bool confirmTagSeen(const std::string & frame, const std::string & tag_frame);
  bool centerOnTag();
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr search_cmd_pub_;
  double tag_search_angle_{0.0};
  double tag_search_speed_{0.05};
  double tag_search_look_step_{0.175};
  double tag_search_look_time_{0.8};
  SearchLook search_look_;
  DetectionStall centering_stall_;
  TagSearchState tag_search_;

  // 도크 yaw 고정 (staging_yaw_lock.cpp)
  void configureYawLock(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void rememberStagingYaw(const DockSample & dock, const std::string & frame);
  void lockDockYaw(geometry_msgs::msg::PoseStamped & pose);
  bool lock_dock_yaw_to_staging_{false};
  double locked_yaw_timeout_{150.0};
  bool locked_yaw_valid_{false};
  double locked_yaw_{0.0};
  std::string locked_yaw_frame_;
  rclcpp::Time locked_yaw_time_{0, 0, RCL_ROS_TIME};

  // 마지막 구간 heading 우선 (approach_shaping.cpp)
  void configureApproachShaping(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name);
  void shapeFinalApproach(geometry_msgs::msg::PoseStamped & pose);

  // Subscribers
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr docking_status_sub_;

  // Service Clients
  rclcpp::Client<interfaces::srv::ToggleOn>::SharedPtr toggle_on_client_;

  // Parameters
  std::string marker_family_;
  // 마커 종류(AprilTag·ArUco·AR 태그)마다: 프레임 접두어, 번호 토픽, 최근 보인 번호. AprilTag 는 marker_family_·"detections"
  std::array<std::string, kMarkerKinds> marker_prefixes_;
  std::array<std::string, kMarkerKinds> marker_topics_;
  std::array<RecentTagIds, kMarkerKinds> recent_markers_;
  std::array<rclcpp::Subscription<apriltag_msgs::msg::AprilTagDetectionArray>::SharedPtr, kMarkerKinds> marker_subs_;
  // ArUco·AR 태그 한 변 (m, 관제가 목표 직전에 marker_size 로 넣는다). AprilTag 는 tag_size_
  std::atomic<double> marker_size_{0.1};
  std::string camera_frame_;
  std::string docking_status_topic_;
  int contact_status_val_;
  // 이번 도킹에서 고른 태그 번호 (-1 이면 아직 없음). dock id 가 빈 목표에서 staging·확인·접근이 같은 태그를 보게 한다
  std::atomic<int> session_tag_id_{-1};
  // 구독 콜백과 도킹 액션 스레드가 같이 읽고 쓴다
  std::atomic<int> current_docking_status_;
  bool tag_tf_as_detection_;
  bool charge_requires_contact_;
  double blind_approach_distance_;
  double blind_approach_timeout_;
  // 접근 중 태그를 놓치면 이 거리 안에서는 마지막 검출 자세 쪽으로 몰아 다시 찾는다 (0 이면 끔)
  double lost_tag_reacquire_distance_{0.0};
  // 놓친 뒤 이 시간 안에 다시 보이지 않으면 검출 실패로 멈춘다 (s)
  double lost_tag_reacquire_time_{3.0};
  // 켜면 놓친 뒤 시간 제한(reacquire_time·blind_approach_timeout) 없이 마지막 검출 자세로 계속 들어간다.
  // 관제가 도킹 목표 직전에 관리자 설정 값을 넣는다 (파라미터 콜백 스레드와 도킹 액션 스레드가 같이 본다)
  std::atomic<bool> lost_tag_continue_{false};
  std::string approach_param_prefix_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr approach_param_handle_;
  // 켜면 접근 중에는 자세 도착을 도착으로 보지 않고 접점 신호까지 도크 자세 너머 push_until_contact_max 만큼 더 민다
  std::atomic<bool> push_until_contact_{false};
  double push_until_contact_max_{0.10};
  std::atomic<bool> push_logged_{false};
  std::atomic<int64_t> approach_activity_ns_{0};
  double undock_tag_distance_;
  double undock_tag_lateral_;
  geometry_msgs::msg::PoseStamped last_detected_dock_pose_;
  rclcpp::Time last_detection_time_;

  // 태그 정렬 staging 파라미터
  bool tag_staging_;
  double tag_staging_distance_;
  double tag_staging_distance_min_;
  double tag_staging_distance_max_;
  double tag_staging_sample_time_;
  int tag_staging_min_samples_;
  double tag_staging_max_age_;
  double tag_staging_max_tag_distance_;
  double tag_staging_max_oblique_;
  double tag_staging_skip_lateral_;
  double tag_staging_skip_yaw_;
  double tag_size_;
  double tag_min_pixels_;
  double tag_image_margin_;
  std::string camera_info_topic_;
  std::string tag_staging_frame_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  std::mutex intrinsics_mutex_;
  CameraIntrinsics intrinsics_;

  // 범퍼 정지 파라미터
  std::string bumper_topic_;
  int bumper_mask_{1};
  double bumper_grace_{0.0};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr bumper_sub_;
  // 눌리기 시작한 ROS 시각(ns), 안 눌렸으면 0
  std::atomic<int64_t> bumper_pressed_since_ns_{0};
  std::atomic<int64_t> bumper_last_msg_ns_{0};
  // 언도킹(후진) 중 이 비트가 눌리면 멈춘다. 0 이면 보지 않는다 (MH 는 뒤 범퍼 0x08)
  int undock_bumper_mask_{0};
  std::atomic<int> bumper_last_data_{0};

  // 도킹 영점 파라미터 (관제가 도킹 직전에 바꾼다)
  std::string offset_param_prefix_;
  std::atomic<double> dock_offset_x_{0.0};
  std::atomic<double> dock_offset_y_{0.0};
  std::atomic<double> dock_offset_yaw_{0.0};
  // 도착 판정을 도크 축 깊이만으로 한다 (좌우 잔여 오차가 docking_threshold 보다 커도 멈추게)
  bool docked_by_depth_{false};
  // charge_requires_contact 일 때 깊이 도착 판정을 도크 자세보다 이만큼 깊게 둔다 (m, 0 이면 끔)
  double contact_overtravel_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr offset_param_handle_;

  // 마지막 구간 heading 우선 파라미터
  double heading_priority_near_{0.0};
  double heading_priority_far_{0.0};
  // 라이다 모드 전용 값. 음수면 위 태그 값을 그대로 쓴다
  double lidar_heading_priority_near_{-1.0};
  double lidar_heading_priority_far_{-1.0};
};

}  // namespace tetra_docking
