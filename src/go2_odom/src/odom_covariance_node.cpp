// Injects diagonal pose/twist covariance matrices into nav_msgs/Odometry messages.
//
// /utlidar/robot_odom from the Unitree Go2 publishes with zero covariance matrices,
// which robot_localization silently ignores. This node injects physically reasonable
// diagonal values so the EKF can properly weight each measurement.
//
// C++ port of odom_covariance_node.py: same topics, parameters and output. The odometry
// arrives at a high rate, and the Python version cost about a quarter of a CPU core.

#include <array>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

using nav_msgs::msg::Odometry;

namespace
{
// Flat row-major 6x6 matrix with the given diagonal
std::array<double, 36> diagonal6(const std::vector<double> & diag, const std::string & name)
{
  if (diag.size() != 6) {
    throw std::invalid_argument(name + " needs 6 values, got " + std::to_string(diag.size()));
  }
  std::array<double, 36> cov{};
  for (size_t i = 0; i < 6; ++i) {
    cov[i * 7] = diag[i];
  }
  return cov;
}
}  // namespace

class OdomCovarianceNode : public rclcpp::Node
{
public:
  OdomCovarianceNode()
  : Node("odom_covariance_node")
  {
    // 6-element diagonal for pose [x, y, z, roll, pitch, yaw] in m² and rad²
    pose_cov_ = diagonal6(
      declare_parameter("pose_covariance_diagonal",
      std::vector<double>{0.01, 0.01, 0.1, 0.1, 0.1, 0.05}),
      "pose_covariance_diagonal");
    // 6-element diagonal for twist [vx, vy, vz, vroll, vpitch, vyaw]
    twist_cov_ = diagonal6(
      declare_parameter("twist_covariance_diagonal",
      std::vector<double>{0.01, 0.05, 0.1, 0.1, 0.1, 0.02}),
      "twist_covariance_diagonal");

    pub_ = create_publisher<Odometry>("odom_out", 10);
    sub_ = create_subscription<Odometry>(
      "odom_in", 10, [this](Odometry::UniquePtr msg) {on_odom(std::move(msg));});
  }

private:
  void on_odom(Odometry::UniquePtr msg)
  {
    // Re-stamp to Jetson clock so the EKF and RTAB-Map approx_sync can match
    // this odom against the cloud (which is also re-stamped). The Go2's clock
    // is offset from the Jetson's by a fixed delta (observed ~113 s in testing).
    // frame_id, child_frame_id, pose and twist pass through.
    msg->header.stamp = now();
    msg->pose.covariance = pose_cov_;
    msg->twist.covariance = twist_cov_;
    pub_->publish(std::move(msg));
  }

  std::array<double, 36> pose_cov_{};
  std::array<double, 36> twist_cov_{};
  rclcpp::Publisher<Odometry>::SharedPtr pub_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomCovarianceNode>());
  rclcpp::shutdown();
  return 0;
}
