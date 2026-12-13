#pragma once

#include <rclcpp/rclcpp.hpp>

namespace nav_goal_ros {

rclcpp::Node::SharedPtr make_node(const rclcpp::NodeOptions& options);

}  // namespace nav_goal_ros
