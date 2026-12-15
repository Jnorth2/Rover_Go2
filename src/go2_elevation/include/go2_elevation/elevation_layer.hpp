#ifndef GO2_ELEVATION__ELEVATION_LAYER_HPP_
#define GO2_ELEVATION__ELEVATION_LAYER_HPP_

#include <mutex>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace go2_elevation
{

/// Adds a prior cost grid (terrain slope) to a costmap in the same frame.
///
/// nav2's StaticLayer can't do this on top of a SLAM map: it treats "unknown" as the
/// highest cost, so either the prior is lost wherever the SLAM map is still unknown,
/// or cells without prior wipe out what the map knows. Here the higher cost wins,
/// cells without prior leave the costmap alone, and a prior turns unknown into known.
class ElevationLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j) override;
  void reset() override;
  void matchSize() override;
  bool isClearable() override {return false;}

private:
  void onGrid(nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg);

  std::mutex mutex_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr grid_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr sub_;
  bool redraw_{true};       // the whole costmap needs the prior, not just what changed
  double origin_x_{0.0}, origin_y_{0.0};
  double robot_x_{0.0}, robot_y_{0.0};

  int unknown_cost_{0};
  double robot_clear_radius_{0.0};
};

}  // namespace go2_elevation

#endif  // GO2_ELEVATION__ELEVATION_LAYER_HPP_
