"""ArUco(aruco_ros marker_publisher)·AR 태그(ar_track_alvar individualMarkersNoKinect) 검출 중계 노드.

검출을 AprilTag 축으로 돌려 TF <접두어><번호>(부모: 카메라 광학 프레임)와 AprilTagDetectionArray(번호만)로 낸다.
tetra_docking 플러그인은 detection_source 가 aruco / ar_track_alvar 일 때 이 번호 토픽과 TF 를 쓴다 (marker_sources.cpp).
관제 API 가 그 방식이 필요할 때만 tetra_bringup dock_marker_detector.launch.py 로 검출기와 함께 띄운다.

파라미터
  source        aruco | ar_track_alvar
  input_topic   검출기 출력 (aruco: aruco_msgs/MarkerArray, ar_track_alvar: ar_track_alvar_msgs/AlvarMarkers)
  output_topic  번호 목록 (기본 /dock_markers/<source>/detections)
  frame_prefix  TF 프레임 접두어 (기본 aruco: / alvar:)
"""

import importlib

import rclpy
from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster

from tetra_dock_markers.convert import SOURCES, relay_markers

MESSAGE_TYPES = {
    'aruco': ('aruco_msgs.msg', 'MarkerArray'),
    'ar_track_alvar': ('ar_track_alvar_msgs.msg', 'AlvarMarkers'),
}


def marker_pose(marker):
    """aruco Marker.pose 는 PoseWithCovariance, AlvarMarker.pose 는 PoseStamped 라 둘 다 .pose 아래에 Pose 가 있다."""
    return marker.pose.pose


class MarkerRelay(Node):

    def __init__(self) -> None:
        super().__init__('dock_marker_relay')
        source = self.declare_parameter('source', 'aruco').value
        if source not in SOURCES:
            raise ValueError(f'source must be one of {sorted(SOURCES)}, got {source!r}')
        default_prefix, default_output = SOURCES[source]
        input_topic = self.declare_parameter('input_topic', '').value
        output_topic = self.declare_parameter('output_topic', default_output).value
        self.prefix = self.declare_parameter('frame_prefix', default_prefix).value
        self.source = source
        module_name, type_name = MESSAGE_TYPES[source]
        # 설치 안 된 로봇에서도 패키지는 빌드·설치되게 메시지는 여기서 읽는다
        message_type = getattr(importlib.import_module(module_name), type_name)
        self.publisher = self.create_publisher(AprilTagDetectionArray, output_topic, 10)
        self.broadcaster = TransformBroadcaster(self)
        self.create_subscription(message_type, input_topic, self.on_markers, qos_profile_sensor_data)
        self.get_logger().info(f'{source}: {input_topic} -> {output_topic}, TF {self.prefix}<id>')

    def on_markers(self, msg) -> None:
        entries = []
        for marker in msg.markers:
            pose = marker_pose(marker)
            entries.append((
                marker.id,
                marker.header.frame_id,
                (pose.position.x, pose.position.y, pose.position.z),
                (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w),
            ))
        relayed = relay_markers(entries, msg.header.frame_id, self.prefix)
        transforms = []
        for item in relayed:
            transform = TransformStamped()
            transform.header.stamp = msg.header.stamp
            transform.header.frame_id = item.parent_frame
            transform.child_frame_id = item.child_frame
            (transform.transform.translation.x, transform.transform.translation.y,
             transform.transform.translation.z) = item.position
            (transform.transform.rotation.x, transform.transform.rotation.y,
             transform.transform.rotation.z, transform.transform.rotation.w) = item.orientation
            transforms.append(transform)
        if transforms:
            self.broadcaster.sendTransform(transforms)
        # 빈 결과도 낸다: 플러그인·관제는 번호 목록이 비면 마커가 안 보이는 것으로 본다
        detections = AprilTagDetectionArray()
        detections.header = msg.header
        for item in relayed:
            detection = AprilTagDetection()
            detection.family = self.source
            detection.id = item.marker_id
            detections.detections.append(detection)
        self.publisher.publish(detections)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MarkerRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
