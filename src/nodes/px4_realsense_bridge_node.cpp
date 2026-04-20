#include "PX4_realsense_bridge/PX4_realsense_bridge.h"

#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<bridge::PX4RealsenseBridge>());
  rclcpp::shutdown();
  return 0;
}
