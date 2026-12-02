// Standalone runner: initialization errors must produce a controlled exit,
// rather than an alive node without data or an uncaught exception/core dump.
#include <exception>
#include <memory>

#include "driver_node.h"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    auto node = std::make_shared<livox_ros::DriverNode>(rclcpp::NodeOptions());
    rclcpp::spin(node);
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("livox_lidar_publisher"),
      "Livox driver failed: %s", error.what());
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
