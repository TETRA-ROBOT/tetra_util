// 카메라 마커 종류(AprilTag·ArUco·AR 태그) 다루기 (detection_source.hpp 설명 참고)
//
// AprilTag 는 apriltag_ros 가 "detections" 와 TF tag36h11:<번호> 를 낸다.
// ArUco(aruco_ros)·AR 태그(ar_track_alvar)는 tetra_dock_markers marker_relay 가 AprilTag 와 같은 축으로 돌려
// <접두어><번호> TF 와 AprilTagDetectionArray(번호만) 를 낸다 (tetra_config dock_marker_detector.launch.py, 관제가 필요할 때 띄움).
// 그래서 태그 staging·확인·탐색·yaw 고정·언도킹 판단은 접두어와 번호 목록만 바꿔 그대로 쓴다.
#include "tetra_docking/tetra_charging_dock.hpp"

#include "nav2_util/node_utils.hpp"

namespace tetra_docking
{

void TetraChargingDock::configureMarkerSources(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & name)
{
  auto declare = [&](const std::string & key, const std::string & value) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, rclcpp::ParameterValue(value));
      return node->get_parameter(name + "." + key).as_string();
    };
  marker_prefixes_[0] = marker_family_;
  marker_topics_[0] = "detections";
  // 비우면 그 마커로는 도킹할 수 없다 (파라미터 설정을 거부한다)
  marker_topics_[1] = declare("aruco_detection_topic", "/dock_markers/aruco/detections");
  marker_prefixes_[1] = declare("aruco_frame_prefix", "aruco:");
  marker_topics_[2] = declare("alvar_detection_topic", "/dock_markers/ar_track_alvar/detections");
  marker_prefixes_[2] = declare("alvar_frame_prefix", "alvar:");
  nav2_util::declare_parameter_if_not_declared(node, name + ".marker_size", rclcpp::ParameterValue(0.1));
  marker_size_ = node->get_parameter(name + ".marker_size").as_double();

  for (std::size_t kind = 0; kind < kMarkerKinds; ++kind) {
    if (marker_topics_[kind].empty()) {
      continue;
    }
    marker_subs_[kind] = node->create_subscription<apriltag_msgs::msg::AprilTagDetectionArray>(
      marker_topics_[kind], 10,
      [this, kind](const apriltag_msgs::msg::AprilTagDetectionArray::SharedPtr msg) { recordMarkerIds(kind, *msg); });
  }
}

void TetraChargingDock::recordMarkerIds(std::size_t kind, const apriltag_msgs::msg::AprilTagDetectionArray & msg)
{
  std::vector<int> ids;
  ids.reserve(msg.detections.size());
  for (const auto & detection : msg.detections) {
    ids.push_back(detection.id);
  }
  recent_markers_[kind].record(ids, node_->now().nanoseconds());
}

const std::string & TetraChargingDock::markerPrefix() const
{
  return marker_prefixes_[markerIndex(detectionSource())];
}

RecentTagIds & TetraChargingDock::activeRecentMarkers()
{
  return recent_markers_[markerIndex(detectionSource())];
}

double TetraChargingDock::activeMarkerSize() const
{
  return detectionSource() == DetectionSource::kTag ? tag_size_ : marker_size_.load();
}

}  // namespace tetra_docking
