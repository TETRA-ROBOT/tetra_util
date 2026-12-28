#pragma once

#include <string>

#include "rclcpp_lifecycle/lifecycle_node.hpp"

namespace tetra_docking
{

/**
 * 후진 도킹 보정을 켤지 (backward_fix_version.hpp)
 * @param parameter 파라미터 이름 (<plugin>.jazzy_backward_fix). 값이 있으면 그 값이 우선이다
 */
bool resolveBackwardFix(const rclcpp_lifecycle::LifecycleNode::SharedPtr & node, const std::string & parameter);

}  // namespace tetra_docking
