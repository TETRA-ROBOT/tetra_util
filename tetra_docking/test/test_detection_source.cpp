#include <gtest/gtest.h>

#include "tetra_docking/detection_source.hpp"

using tetra_docking::DetectionSource;
using tetra_docking::isLidarSource;
using tetra_docking::isMarkerSource;
using tetra_docking::markerFrame;
using tetra_docking::parseDetectionSource;

TEST(DetectionSource, ParsesAllMethodsAndLegacyTag)
{
  EXPECT_EQ(parseDetectionSource("tag"), DetectionSource::kTag);
  EXPECT_EQ(parseDetectionSource("apriltag"), DetectionSource::kTag);
  EXPECT_EQ(parseDetectionSource("aruco"), DetectionSource::kAruco);
  EXPECT_EQ(parseDetectionSource("ar_track_alvar"), DetectionSource::kAlvar);
  EXPECT_EQ(parseDetectionSource("lidar"), DetectionSource::kLidar);
  EXPECT_EQ(parseDetectionSource("lidar_line"), DetectionSource::kLidarLine);
  EXPECT_FALSE(parseDetectionSource("alvar").has_value());
  EXPECT_FALSE(parseDetectionSource("").has_value());
}

TEST(DetectionSource, MarkerAndLidarGroups)
{
  EXPECT_TRUE(isMarkerSource(DetectionSource::kAruco));
  EXPECT_TRUE(isMarkerSource(DetectionSource::kAlvar));
  EXPECT_FALSE(isMarkerSource(DetectionSource::kLidarLine));
  EXPECT_TRUE(isLidarSource(DetectionSource::kLidar));
  EXPECT_TRUE(isLidarSource(DetectionSource::kLidarLine));
  EXPECT_FALSE(isLidarSource(DetectionSource::kTag));
}

TEST(DetectionSource, MarkerFrameUsesPrefixOfActiveMarker)
{
  const std::array<std::string, tetra_docking::kMarkerKinds> prefixes{"tag36h11:", "aruco:", "alvar:"};
  EXPECT_EQ(markerFrame(prefixes, DetectionSource::kTag, "3"), "tag36h11:3");
  EXPECT_EQ(markerFrame(prefixes, DetectionSource::kAruco, "3"), "aruco:3");
  EXPECT_EQ(markerFrame(prefixes, DetectionSource::kAlvar, "12"), "alvar:12");
  EXPECT_EQ(markerFrame(prefixes, DetectionSource::kAruco, ""), "");
}

TEST(DetectionSource, UnavailableWhenTheInstanceHasNoTopicForIt)
{
  using tetra_docking::DetectionTopics;
  using tetra_docking::detectionSourceUnavailable;
  DetectionTopics topics;
  topics.markers = {"detections", "/dock_markers/aruco/detections", ""};
  EXPECT_TRUE(detectionSourceUnavailable(DetectionSource::kTag, topics).empty());
  EXPECT_TRUE(detectionSourceUnavailable(DetectionSource::kAruco, topics).empty());
  EXPECT_FALSE(detectionSourceUnavailable(DetectionSource::kAlvar, topics).empty());
  EXPECT_FALSE(detectionSourceUnavailable(DetectionSource::kLidar, topics).empty());
  EXPECT_FALSE(detectionSourceUnavailable(DetectionSource::kLidarLine, topics).empty());
  // 작업대 도크의 lidar 는 ㄷ 자 포트 스캔이다: 거부 이유에 그 파라미터 이름이 나온다
  topics.lidar_param = "pocket_scan_topic";
  EXPECT_NE(detectionSourceUnavailable(DetectionSource::kLidar, topics).find("pocket_scan_topic"), std::string::npos);
  topics.lidar = "/scan_merge";
  topics.line = "/scan_merge";
  EXPECT_TRUE(detectionSourceUnavailable(DetectionSource::kLidar, topics).empty());
  EXPECT_TRUE(detectionSourceUnavailable(DetectionSource::kLidarLine, topics).empty());
}

TEST(DetectionSource, CheckValueRejectsWrongTypeUnknownAndUnavailable)
{
  using tetra_docking::DetectionTopics;
  using tetra_docking::checkDetectionSourceValue;
  DetectionTopics topics;
  topics.line = "/scan";
  DetectionSource out = DetectionSource::kTag;
  EXPECT_FALSE(checkDetectionSourceValue(false, "lidar_line", topics, out).empty());
  EXPECT_FALSE(checkDetectionSourceValue(true, "alvar", topics, out).empty());
  EXPECT_FALSE(checkDetectionSourceValue(true, "lidar", topics, out).empty());
  EXPECT_EQ(out, DetectionSource::kTag);
  EXPECT_TRUE(checkDetectionSourceValue(true, "lidar_line", topics, out).empty());
  EXPECT_EQ(out, DetectionSource::kLidarLine);
}
