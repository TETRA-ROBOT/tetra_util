// <plugin>.jazzy_backward_fix 읽기: YAML 에 true·false 가 있으면 그대로 따르고, 없으면 설치된 opennav_docking 판으로 정한다.
#include "tetra_docking/backward_fix_option.hpp"

#include <fstream>
#include <optional>
#include <sstream>
#include <string>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "tetra_docking/backward_fix_version.hpp"

namespace tetra_docking
{

namespace
{
// 빌드 때가 아니라 실행 때 읽는다: apt 로 Nav2 만 올리고 이 패키지를 다시 빌드하지 않아도 맞아야 한다
std::optional<PackageVersion> installedDockingVersion()
{
  try {
    std::ifstream file(ament_index_cpp::get_package_share_directory("opennav_docking") + "/package.xml");
    std::stringstream xml;
    xml << file.rdbuf();
    return versionFromPackageXml(xml.str());
  } catch (const ament_index_cpp::PackageNotFoundError &) {
    return std::nullopt;
  }
}
}  // namespace

bool resolveBackwardFix(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & parameter)
{
  if (!node->has_parameter(parameter)) {
    // 기본값이 없는 파라미터라 형을 미리 정할 수 없다. 이렇게 해야 "적지 않음"과 false 를 가를 수 있다
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    descriptor.description = "true/false forces the backward docking fix, unset follows the installed opennav_docking version";
    node->declare_parameter(parameter, rclcpp::ParameterValue(), descriptor);
  }
  const rclcpp::Parameter value = node->get_parameter(parameter);
  if (value.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
    RCLCPP_INFO(node->get_logger(), "Backward docking fix %s (set by %s)", value.as_bool() ? "on" : "off", parameter.c_str());
    return value.as_bool();
  }
  const auto version = installedDockingVersion();
  const bool fix = needsBackwardFix(version);
  if (!version) {
    RCLCPP_WARN(node->get_logger(), "opennav_docking version is unknown, backward docking fix off");
  } else {
    RCLCPP_INFO(
      node->get_logger(), "Backward docking fix %s (opennav_docking %d.%d.%d)", fix ? "on" : "off",
      (*version)[0], (*version)[1], (*version)[2]);
  }
  return fix;
}

}  // namespace tetra_docking
