#include "go2_elevation/elevation_layer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace go2_elevation
{

using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

void ElevationLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"ElevationLayer: failed to lock node"};
  }
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("map_topic", rclcpp::ParameterValue(std::string("/elevation_prior")));
  declareParameter("unknown_cost", rclcpp::ParameterValue(50));
  declareParameter("robot_clear_radius", rclcpp::ParameterValue(1.0));
  std::string topic;
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".map_topic", topic);
  node->get_parameter(name_ + ".unknown_cost", unknown_cost_);
  node->get_parameter(name_ + ".robot_clear_radius", robot_clear_radius_);
  unknown_cost_ = std::clamp(unknown_cost_, 0, INSCRIBED_INFLATED_OBSTACLE - 1);

  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    topic, rclcpp::QoS(1).transient_local().reliable(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {onGrid(msg);}, options);

  // Nav2 must come up and run without the prior (no GPS, laptop off)
  current_ = true;
}

void ElevationLayer::onGrid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  const auto & info = msg->info;
  if (msg->header.frame_id != layered_costmap_->getGlobalFrameID()) {
    RCLCPP_ERROR_ONCE(
      logger_, "ElevationLayer: grid is in frame '%s' but the costmap in '%s'; ignored",
      msg->header.frame_id.c_str(), layered_costmap_->getGlobalFrameID().c_str());
    return;
  }
  if (info.resolution <= 0.0 || std::abs(info.origin.orientation.z) > 1e-6 ||
    msg->data.size() != static_cast<size_t>(info.width) * info.height)
  {
    RCLCPP_ERROR_ONCE(logger_, "ElevationLayer: malformed or rotated grid; ignored");
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!grid_) {
    RCLCPP_INFO(logger_, "ElevationLayer: receiving the terrain prior");
  }
  grid_ = msg;
  redraw_ = true;
}

void ElevationLayer::reset()
{
  std::lock_guard<std::mutex> lock(mutex_);
  redraw_ = true;
}

void ElevationLayer::matchSize()
{
  std::lock_guard<std::mutex> lock(mutex_);
  redraw_ = true;
}

void ElevationLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<std::mutex> lock(mutex_);
  robot_x_ = robot_x;
  robot_y_ = robot_y;
  if (!enabled_ || !grid_) {
    return;
  }
  // Cells the other layers touch are reset and refilled in updateCosts anyway. All of
  // the costmap only has to be redone for a new grid or when a rolling costmap moved.
  const auto * master = layered_costmap_->getCostmap();
  if (!redraw_ && master->getOriginX() == origin_x_ && master->getOriginY() == origin_y_) {
    return;
  }
  redraw_ = false;
  origin_x_ = master->getOriginX();
  origin_y_ = master->getOriginY();
  *min_x = std::min(*min_x, origin_x_);
  *min_y = std::min(*min_y, origin_y_);
  *max_x = std::max(*max_x, origin_x_ + master->getSizeInMetersX());
  *max_y = std::max(*max_y, origin_y_ + master->getSizeInMetersY());
}

void ElevationLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!enabled_ || !grid_) {
    return;
  }
  const auto & info = grid_->info;
  const double clear2 = robot_clear_radius_ * robot_clear_radius_;
  unsigned char * costs = master.getCharMap();

  for (int j = min_j; j < max_j; ++j) {
    for (int i = min_i; i < max_i; ++i) {
      double x, y;
      master.mapToWorld(i, j, x, y);
      const int gi = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
      const int gj = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
      if (gi < 0 || gj < 0 || gi >= static_cast<int>(info.width) ||
        gj >= static_cast<int>(info.height))
      {
        continue;
      }
      const int value = grid_->data[static_cast<size_t>(gj) * info.width + gi];
      if (value < 0) {
        continue;
      }
      // 0..99 → below "inscribed", so steep ground is expensive but passable
      int cost = std::min(value, 99) * (INSCRIBED_INFLATED_OBSTACLE - 1) / 99;
      if (value >= 100) {
        // The robot evidently can stand where it is; don't lock it in if the terrain
        // is a little off
        const double dx = x - robot_x_, dy = y - robot_y_;
        if (dx * dx + dy * dy > clear2) {
          cost = LETHAL_OBSTACLE;
        }
      }
      unsigned char & cell = costs[master.getIndex(i, j)];
      cell = static_cast<unsigned char>(
        cell == NO_INFORMATION ? std::max(cost, unknown_cost_) :
        std::max(cost, static_cast<int>(cell)));
    }
  }
}

}  // namespace go2_elevation

PLUGINLIB_EXPORT_CLASS(go2_elevation::ElevationLayer, nav2_costmap_2d::Layer)
