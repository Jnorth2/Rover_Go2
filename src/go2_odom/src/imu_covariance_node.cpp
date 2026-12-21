// Republishes IMU messages with populated covariance matrices and corrected timestamps.
//
// The Go2's UTlidar publishes sensor_msgs/Imu on /utlidar/imu with:
//   - Zero covariances (robot_localization ignores zero-covariance data)
//   - Go2 system clock timestamps (offset from the Jetson's clock by a fixed delta)
//
// This node injects diagonal covariance matrices and re-stamps to Jetson time so the
// EKF can receive all sensor inputs on a common clock.
//
// Orientation covariance_diag < 0 signals "orientation not provided" per REP-145,
// which tells robot_localization to skip orientation fusion from this source.
//
// C++ port of imu_covariance_node.py: same topics, parameters and output. The IMU
// arrives at a high rate, and the Python version cost about a third of a CPU core.

#include <array>
#include <memory>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

using sensor_msgs::msg::Imu;

namespace
{
std::array<double, 9> diagonal3(double value)
{
  return {value, 0.0, 0.0, 0.0, value, 0.0, 0.0, 0.0, value};
}
}  // namespace

class ImuCovarianceNode : public rclcpp::Node
{
public:
  ImuCovarianceNode()
  : Node("imu_covariance_node")
  {
    const double ori_diag = declare_parameter("orientation_covariance_diag", -1.0);
    const double ang_diag = declare_parameter("angular_velocity_covariance_diag", 0.001);
    const double lin_diag = declare_parameter("linear_acceleration_covariance_diag", 0.01);

    // REP-145: orientation_covariance[0] = -1 means orientation unavailable
    if (ori_diag < 0.0) {
      ori_cov_.fill(0.0);
      ori_cov_[0] = -1.0;
    } else {
      ori_cov_ = diagonal3(ori_diag);
    }
    ang_cov_ = diagonal3(ang_diag);
    lin_cov_ = diagonal3(lin_diag);

    pub_ = create_publisher<Imu>("imu_out", 10);
    sub_ = create_subscription<Imu>(
      "imu_in", 10, [this](Imu::UniquePtr msg) {on_imu(std::move(msg));});
  }

private:
  void on_imu(Imu::UniquePtr msg)
  {
    // Re-stamp to Jetson clock so EKF inputs share a common time reference.
    // The Go2's clock is offset from the Jetson's; without this the EKF
    // cannot sync odom and IMU measurements correctly.
    // frame_id, orientation, angular velocity and linear acceleration pass through.
    msg->header.stamp = now();
    msg->orientation_covariance = ori_cov_;
    msg->angular_velocity_covariance = ang_cov_;
    msg->linear_acceleration_covariance = lin_cov_;
    pub_->publish(std::move(msg));
  }

  std::array<double, 9> ori_cov_{};
  std::array<double, 9> ang_cov_{};
  std::array<double, 9> lin_cov_{};
  rclcpp::Publisher<Imu>::SharedPtr pub_;
  rclcpp::Subscription<Imu>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuCovarianceNode>());
  rclcpp::shutdown();
  return 0;
}
