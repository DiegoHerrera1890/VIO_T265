#ifndef PX4_REALSENSE_BRIDGE_H
#define PX4_REALSENSE_BRIDGE_H

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

namespace bridge {

class PX4RealsenseBridge : public rclcpp::Node {
 public:
  PX4RealsenseBridge();

 private:
  void odomCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void watchdogTick();

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr vision_odom_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

  rclcpp::Time last_callback_time_;
  bool first_pose_received_{false};
  bool stream_healthy_{false};
};

}  // namespace bridge

#endif  // PX4_REALSENSE_BRIDGE_H
