// 작업대(싣기·내리기·워크스테이션) 도크. 도착하면 리프트 CN 명령을 한 번 낸다.
// 도크를 찾는 방식(detection_source)은 src/lift_detection.cpp, ㄷ 자 포트(lidar)는 src/lift_pocket.cpp.
#include "tetra_docking/tetra_lift_dock.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace tetra_docking
{

TetraLiftDock::TetraLiftDock()
: SimpleNonChargingDock(),
  marker_family_("tag36h11:"),
  camera_frame_("camera"),
  lift_action_mode_(1),
  lift_executed_(false),
  current_conveyor_sensor_(0)
{
  for (auto & id : latest_marker_ids_) {
    id = -1;
  }
}

void TetraLiftDock::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & name, std::shared_ptr<tf2_ros::Buffer> tf)
{
  SimpleNonChargingDock::configure(parent, name, tf);
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock parent node in TetraLiftDock::configure"};
  }

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".marker_family", rclcpp::ParameterValue("tag36h11:"));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".camera_frame", rclcpp::ParameterValue("camera"));
  // 보드 CN 코드: 1 싣기(올림), 0 내리기(내림), H 는 2 최대 높이. 음수면 보내지 않는다:
  // 리프트가 적재 장치가 아닌 모델(MH 허리 리프트)이나 CN 이 컨베이어를 돌리는 로봇은 관제가 장치를 움직인다
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lift_action_mode", rclcpp::ParameterValue(1));

  node->get_parameter(name + ".marker_family", marker_family_);
  node->get_parameter(name + ".camera_frame", camera_frame_);
  node->get_parameter(name + ".lift_action_mode", lift_action_mode_);

  conveyor_sensor_sub_ = node->create_subscription<std_msgs::msg::Int32>(
    "conveyor_sensor", 1,
    std::bind(&TetraLiftDock::conveyorSensorCallback, this, std::placeholders::_1));

  lift_client_ = node->create_client<interfaces::srv::ConveyorAutoMovement>("conveyor_auto_move_cmd");
  // 도착·멈춤 때 0 속도. 도킹 서버와 같은 노드라 cmd_vel 리매핑(cmd_vel_nav2)을 따른다 (contact_stop.cpp 와 같음)
  stop_pub_ = rclcpp::create_publisher<geometry_msgs::msg::Twist>(node->get_node_topics_interface(), "cmd_vel", rclcpp::QoS(1));

  configurePocket(node, name);
  configurePocketAlign(node, name);
  configureDetection(node, name);
  configureMarkerOffset(node, name);
  undock_distance_.configure(node, name);
  bumper_contact_.configure(node, name, tf, base_frame_id_);

  RCLCPP_INFO(
    node_->get_logger(),
    "Configured TetraLiftDock plugin %s: detection_source=%s, family=%s, lift CN code=%d",
    name.c_str(), detectionSourceName(detectionSource()), marker_family_.c_str(), lift_action_mode_);
}

void TetraLiftDock::conveyorSensorCallback(const std_msgs::msg::Int32::SharedPtr msg)
{
  current_conveyor_sensor_ = msg->data;
}

bool TetraLiftDock::refineLiftPose(geometry_msgs::msg::PoseStamped & pose, const std::string & id)
{
  switch (detectionSource()) {
    case DetectionSource::kLidar:
      return refineFromPocket(pose);
    case DetectionSource::kLidarLine:
      return refineFromLine(pose);
    default:
      break;
  }
  if (refineFromMarker(pose, id)) {
    return true;
  }
  // 입구 앞 정렬 중에는 등록 자세로 넘어가지 않는다. 넘어가면 true 라 도킹 서버가 초기 인식을 끝내고 graceful 제어기 명령을
  // 정렬 명령과 같은 cmd_vel 에 같이 내, 정렬이 매번 축 반대쪽 2~3 cm 로 끝났다 (실기 H 2026-12-22 12:39, 3 번 모두 실패)
  if (markerAligning()) {
    return false;
  }
  return SimpleNonChargingDock::getRefinedPose(pose, id);
}

bool TetraLiftDock::isDocked()
{
  // 언도킹: 도킹 중이 아닌데 포트 안에 서 있다. 리프트는 움직이지 않는다 (아래 CN 은 도착 때만)
  if (detectionSource() == DetectionSource::kLidar && standingInPocket()) {
    return true;
  }
  if (standingByRequest()) {
    return true;
  }
  bool docked = false;
  if (bumper_contact_.enabled()) {
    // 범퍼 접촉 도크는 자세·포트 깊이가 아니라 범퍼 눌림으로만 도착을 본다 (lift_bumper.cpp)
    docked = isDockedByBumper();
  } else {
    switch (detectionSource()) {
      case DetectionSource::kLidar:
        docked = isDockedInPocket();
        break;
      case DetectionSource::kLidarLine:
        docked = isDockedAtLine();
        break;
      default:
        docked = SimpleNonChargingDock::isDocked();
        break;
    }
  }
  // 접근 중(아직 도킹 전)에 플래그를 내린다. 예전에는 한 번 올린 뒤 내리는 곳이 없어
  // docking_server 가 살아 있는 동안 두 번째 도킹부터 리프트가 움직이지 않았다
  if (!docked) {
    lift_executed_ = false;
  } else if (!lift_executed_) {
    lift_executed_ = executeLiftAction();
  }
  return docked;
}

bool TetraLiftDock::executeLiftAction()
{
  if (lift_action_mode_ < 0) {
    return true;
  }
  // 서비스가 아직 없으면 실행한 것으로 치지 않아 다음 isDocked 호출에서 다시 시도한다
  if (!lift_client_->service_is_ready()) {
    RCLCPP_WARN(node_->get_logger(), "Lift service not ready; will retry");
    return false;
  }
  auto req = std::make_shared<interfaces::srv::ConveyorAutoMovement::Request>();
  req->start = lift_action_mode_;
  lift_client_->async_send_request(req);
  RCLCPP_INFO(node_->get_logger(), "Executed lift action: CN%d", lift_action_mode_);
  return true;
}

}  // namespace tetra_docking

PLUGINLIB_EXPORT_CLASS(tetra_docking::TetraLiftDock, opennav_docking_core::ChargingDock)
