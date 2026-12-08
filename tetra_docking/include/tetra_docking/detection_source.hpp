#pragma once

// 도크를 무엇으로 찾는가 (관제 옵션 dock_detection → <플러그인>.detection_source). ROS 없이 테스트한다 (test/test_detection_source.cpp)
//
// 카메라 마커는 셋이다: AprilTag(apriltag_ros), ArUco(aruco_ros), AR 태그(ar_track_alvar). 플러그인의 태그 단계
// (staging·확인·탐색·yaw 고정)는 마커 TF 하나와 "최근 보인 번호" 목록만 쓰므로, 마커마다 프레임 접두어와 번호 토픽만 다르다.
// ArUco·AR 태그는 tetra_dock_markers marker_relay 가 AprilTag 와 같은 축(z 가 카메라 쪽, x 가 영상 왼쪽)으로 돌려
// <접두어><번호> TF 와 AprilTagDetectionArray 번호 목록으로 다시 낸다.
// 라이다는 둘이다: 스테이션의 V 자 홈(line_docking_detector, EDU)과 직선 판(스캔에서 길이 범위 안의 직선을 찾고 그 직선 기준 자리, line_dock.hpp).

#include <array>
#include <cstddef>
#include <optional>
#include <string>

namespace tetra_docking
{

enum class DetectionSource { kTag, kAruco, kAlvar, kLidar, kLidarLine };

/** 카메라 마커 종류 수 (AprilTag, ArUco, AR 태그). markerIndex 의 범위 */
constexpr std::size_t kMarkerKinds = 3;

/**
 * @param value 파라미터 문자열. "tag" 는 예전 이름이고 "apriltag" 와 같다
 * @returns 모르는 값이면 비어 있다 (파라미터 설정을 거부한다)
 */
inline std::optional<DetectionSource> parseDetectionSource(const std::string & value)
{
  if (value == "tag" || value == "apriltag") {
    return DetectionSource::kTag;
  }
  if (value == "aruco") {
    return DetectionSource::kAruco;
  }
  if (value == "ar_track_alvar") {
    return DetectionSource::kAlvar;
  }
  if (value == "lidar") {
    return DetectionSource::kLidar;
  }
  if (value == "lidar_line") {
    return DetectionSource::kLidarLine;
  }
  return std::nullopt;
}

inline const char * detectionSourceName(DetectionSource source)
{
  switch (source) {
    case DetectionSource::kAruco: return "aruco";
    case DetectionSource::kAlvar: return "ar_track_alvar";
    case DetectionSource::kLidar: return "lidar";
    case DetectionSource::kLidarLine: return "lidar_line";
    case DetectionSource::kTag:
    default: return "tag";
  }
}

/** 카메라 마커로 찾는가 (태그 staging·확인·탐색을 쓴다) */
inline bool isMarkerSource(DetectionSource source)
{
  return source == DetectionSource::kTag || source == DetectionSource::kAruco || source == DetectionSource::kAlvar;
}

/** 라이다로 찾는가 (태그 staging 없이 등록된 도크 자세 앞에서 시작한다) */
inline bool isLidarSource(DetectionSource source)
{
  return source == DetectionSource::kLidar || source == DetectionSource::kLidarLine;
}

/** @returns 마커 종류 번호 (0 AprilTag, 1 ArUco, 2 AR 태그). 라이다면 0 (태그 경로는 쓰이지 않는다) */
inline std::size_t markerIndex(DetectionSource source)
{
  switch (source) {
    case DetectionSource::kAruco: return 1;
    case DetectionSource::kAlvar: return 2;
    default: return 0;
  }
}

/**
 * 도킹에 쓸 마커 TF 프레임. 예전에는 어디서나 "tag36h11:" + 번호였다
 * @param prefixes 마커 종류마다 프레임 접두어 (marker_family, aruco_frame_prefix, alvar_frame_prefix)
 * @param id 마커 번호 (dock id). 비어 있으면 빈 문자열
 */
inline std::string markerFrame(
  const std::array<std::string, kMarkerKinds> & prefixes, DetectionSource source, const std::string & id)
{
  if (id.empty()) {
    return std::string();
  }
  return prefixes[markerIndex(source)] + id;
}

/**
 * 한 도크 인스턴스가 방식마다 쓰는 입력 토픽. 비면 그 방식은 이 인스턴스에서 쓸 수 없다.
 * 충전 도크(TetraChargingDock)와 작업대 도크(TetraLiftDock)가 같은 판단을 쓴다. "lidar" 가 뜻하는 모양만 다르다:
 * 충전 도크는 스테이션 V 자 홈(lidar_detection_topic), 작업대 도크는 ㄷ 자 포트(pocket_scan_topic)
 */
struct DetectionTopics
{
  std::string lidar;
  /** 거부 이유에 쓸 lidar 파라미터 이름 (lidar_detection_topic | pocket_scan_topic) */
  std::string lidar_param{"lidar_detection_topic"};
  std::string line;
  std::array<std::string, kMarkerKinds> markers;
};

/** @returns 이 인스턴스에서 그 방식을 쓸 수 없으면 이유, 쓸 수 있으면 빈 문자열 */
inline std::string detectionSourceUnavailable(DetectionSource source, const DetectionTopics & topics)
{
  switch (source) {
    case DetectionSource::kLidar:
      return topics.lidar.empty() ?
             "lidar detection is not configured for this dock (" + topics.lidar_param + " is empty)" : std::string();
    case DetectionSource::kLidarLine:
      return topics.line.empty() ? "line detection is not configured for this dock (line_scan_topic is empty)" : std::string();
    case DetectionSource::kAruco:
    case DetectionSource::kAlvar:
      return topics.markers[markerIndex(source)].empty() ?
             std::string(detectionSourceName(source)) + " markers are not configured for this dock (detection topic is empty)" :
             std::string();
    case DetectionSource::kTag:
    default:
      return std::string();
  }
}

/**
 * detection_source 파라미터 설정 요청 하나를 검사한다 (두 플러그인의 on-set-parameters 콜백이 같이 쓴다)
 * @param is_string 파라미터 형식이 문자열인가
 * @param value 문자열 값
 * @param out 쓸 수 있으면 그 방식
 * @returns 거부 이유. 받아들이면 빈 문자열
 */
inline std::string checkDetectionSourceValue(
  bool is_string, const std::string & value, const DetectionTopics & topics, DetectionSource & out)
{
  if (!is_string) {
    return "detection_source must be a string (tag | aruco | ar_track_alvar | lidar | lidar_line)";
  }
  const auto source = parseDetectionSource(value);
  if (!source) {
    return "detection_source must be tag, apriltag, aruco, ar_track_alvar, lidar or lidar_line";
  }
  const std::string unavailable = detectionSourceUnavailable(*source, topics);
  if (unavailable.empty()) {
    out = *source;
  }
  return unavailable;
}

}  // namespace tetra_docking
