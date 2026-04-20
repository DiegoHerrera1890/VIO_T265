#include "PX4_realsense_bridge/PX4_realsense_bridge.h"

#include <chrono>

namespace bridge {

using std::chrono_literals::operator""ms;
using VehicleOdometry = px4_msgs::msg::VehicleOdometry;

namespace {

// Covariance[0] values the T265 driver emits as a confidence proxy.
constexpr double kCovHigh = 0.01;
constexpr double kCovMedium = 0.1;

int8_t qualityFromCovariance(double cov) {
  if (cov == kCovHigh) return 100;
  if (cov == kCovMedium) return 50;
  if (cov > kCovMedium) return 0;
  return 50;
}

}  // namespace

PX4RealsenseBridge::PX4RealsenseBridge()
    : rclcpp::Node("px4_realsense_bridge"),
      last_callback_time_(this->now()) {
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/camera/odom/sample_throttled",
      rclcpp::SensorDataQoS(),
      std::bind(&PX4RealsenseBridge::odomCallback, this, std::placeholders::_1));

  vision_odom_pub_ = this->create_publisher<VehicleOdometry>(
      "/fmu/in/vehicle_visual_odometry",
      rclcpp::QoS(1).best_effort());

  watchdog_timer_ = this->create_wall_timer(
      500ms, std::bind(&PX4RealsenseBridge::watchdogTick, this));
}

void PX4RealsenseBridge::odomCallback(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  VehicleOdometry out;

  // PX4 expects microseconds. Use the sensor stamp for timestamp_sample and
  // the current node clock for timestamp.
  const uint64_t stamp_us =
      static_cast<uint64_t>(rclcpp::Time(msg->header.stamp).nanoseconds() / 1000);
  out.timestamp_sample = stamp_us;
  out.timestamp = static_cast<uint64_t>(this->now().nanoseconds() / 1000);

  out.pose_frame = VehicleOdometry::POSE_FRAME_FRD;
  out.velocity_frame = VehicleOdometry::VELOCITY_FRAME_BODY_FRD;

  // FLU-world -> FRD-world: negate y and z.
  const auto& p = msg->pose.pose.position;
  out.position = {static_cast<float>(p.x),
                  static_cast<float>(-p.y),
                  static_cast<float>(-p.z)};

  // Quaternion FLU-body in FLU-world -> FRD-body in FRD-world: flip y,z.
  // px4_msgs stores q as [w, x, y, z].
  const auto& q = msg->pose.pose.orientation;
  out.q = {static_cast<float>(q.w),
           static_cast<float>(q.x),
           static_cast<float>(-q.y),
           static_cast<float>(-q.z)};

  // Twist in nav_msgs is in child_frame_id (T265 body, FLU). -> BODY_FRD.
  const auto& lv = msg->twist.twist.linear;
  const auto& av = msg->twist.twist.angular;
  out.velocity = {static_cast<float>(lv.x),
                  static_cast<float>(-lv.y),
                  static_cast<float>(-lv.z)};
  out.angular_velocity = {static_cast<float>(av.x),
                          static_cast<float>(-av.y),
                          static_cast<float>(-av.z)};

  // Diagonal entries of the 6x6 covariance. Variance is invariant under axis
  // negation, so no sign flips are needed.
  const auto& pc = msg->pose.covariance;
  out.position_variance = {static_cast<float>(pc[0]),
                           static_cast<float>(pc[7]),
                           static_cast<float>(pc[14])};
  out.orientation_variance = {static_cast<float>(pc[21]),
                              static_cast<float>(pc[28]),
                              static_cast<float>(pc[35])};
  const auto& tc = msg->twist.covariance;
  out.velocity_variance = {static_cast<float>(tc[0]),
                           static_cast<float>(tc[7]),
                           static_cast<float>(tc[14])};

  out.reset_counter = 0;
  out.quality = qualityFromCovariance(pc[0]);

  vision_odom_pub_->publish(out);

  last_callback_time_ = this->now();
  first_pose_received_ = true;
  if (!stream_healthy_) {
    RCLCPP_INFO(this->get_logger(), "T265 stream healthy");
    stream_healthy_ = true;
  }
}

void PX4RealsenseBridge::watchdogTick() {
  if (!first_pose_received_) return;

  const auto elapsed = this->now() - last_callback_time_;
  if (elapsed > rclcpp::Duration::from_seconds(0.5)) {
    if (stream_healthy_) {
      RCLCPP_WARN(this->get_logger(),
                  "Stopped receiving data from T265 (%.2fs since last sample)",
                  elapsed.seconds());
      stream_healthy_ = false;
    }
  }
}

}  // namespace bridge
