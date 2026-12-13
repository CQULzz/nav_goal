#include "nav_goal_ros/node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(nav_goal_ros::make_node(rclcpp::NodeOptions{}));
  rclcpp::shutdown();
  return 0;
}
