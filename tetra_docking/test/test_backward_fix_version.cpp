#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "tetra_docking/backward_fix_option.hpp"
#include "tetra_docking/backward_fix_version.hpp"

using tetra_docking::needsBackwardFix;
using tetra_docking::parsePackageVersion;
using tetra_docking::resolveBackwardFix;
using tetra_docking::versionFromPackageXml;

namespace
{
const char kParameter[] = "tetra_charging_dock.jazzy_backward_fix";

rclcpp_lifecycle::LifecycleNode::SharedPtr makeNode(const std::vector<rclcpp::Parameter> & overrides)
{
  return std::make_shared<rclcpp_lifecycle::LifecycleNode>(
    "backward_fix_test", rclcpp::NodeOptions().parameter_overrides(overrides));
}
}  // namespace

TEST(BackwardFixVersion, OnlyServersBefore1312NeedTheFix)
{
  EXPECT_TRUE(needsBackwardFix(parsePackageVersion("1.3.10")));
  EXPECT_TRUE(needsBackwardFix(parsePackageVersion("1.3.11")));
  EXPECT_FALSE(needsBackwardFix(parsePackageVersion("1.3.12")));
  EXPECT_FALSE(needsBackwardFix(parsePackageVersion("1.3.14")));
  EXPECT_FALSE(needsBackwardFix(parsePackageVersion("1.4.0")));
  EXPECT_TRUE(needsBackwardFix(parsePackageVersion("1.3.9")));
  EXPECT_FALSE(needsBackwardFix(parsePackageVersion("unknown")));
}

TEST(BackwardFixVersion, ReadsThePackageXmlVersion)
{
  const auto version = versionFromPackageXml(
    "<?xml version=\"1.0\"?>\n<package format=\"3\">\n  <name>opennav_docking</name>\n  <version>1.3.14</version>\n</package>");
  ASSERT_TRUE(version.has_value());
  EXPECT_EQ((*version)[2], 14);
  EXPECT_FALSE(versionFromPackageXml("").has_value());
  EXPECT_FALSE(versionFromPackageXml("<?xml version=\"1.0\"?><package/>").has_value());
}

// YAML 값이 있으면 판과 상관없이 그 값이다
TEST(BackwardFixVersion, YamlValueWins)
{
  EXPECT_TRUE(resolveBackwardFix(makeNode({rclcpp::Parameter(kParameter, true)}), kParameter));
  EXPECT_FALSE(resolveBackwardFix(makeNode({rclcpp::Parameter(kParameter, false)}), kParameter));
}

// 적지 않으면 이 PC 에 설치된 판을 따른다. 두 번 불러도(Nav2 를 다시 configure) 던지지 않는다
TEST(BackwardFixVersion, UnsetFollowsTheInstalledServer)
{
  const auto node = makeNode({});
  const auto installed = parsePackageVersion(OPENNAV_DOCKING_VERSION);
  ASSERT_TRUE(installed.has_value());
  EXPECT_EQ(resolveBackwardFix(node, kParameter), needsBackwardFix(installed));
  EXPECT_EQ(resolveBackwardFix(node, kParameter), needsBackwardFix(installed));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
