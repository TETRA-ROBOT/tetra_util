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
