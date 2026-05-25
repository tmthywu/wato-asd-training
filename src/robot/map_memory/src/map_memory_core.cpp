#include "map_memory_core.hpp"

namespace robot
{

  MapMemoryCore::MapMemoryCore(const rclcpp::Logger &logger)
      : logger_(logger) {}

  void MapMemoryCore::resetCoordinateInitialization()
  {
    coordinates_initialized_ = false;
  }

  void MapMemoryCore::updateRobotPosition(const nav_msgs::msg::Odometry::SharedPtr odom)
  {
    if (!coordinates_initialized_)
    {
      x_last = odom->pose.pose.position.x;
      y_last = odom->pose.pose.position.y;
      x_current = x_last;
      y_current = y_last;
      coordinates_initialized_ = 1;
      return;
    }

    x_current = odom->pose.pose.position.x;
    y_current = odom->pose.pose.position.y;
  }

  bool MapMemoryCore::shouldAndCanUpdateMap()
  {
    if (computeDistance() >= distance_threshold_ && costmap_updated_)
    {
      return true;
    }
    return false;
  }

  void MapMemoryCore::updateLatestCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr costmap)
  {
    latest_costmap_ = *costmap;
    costmap_updated_ = true;
  }

  nav_msgs::msg::OccupancyGrid MapMemoryCore::updateMap()
  {
    // latest costmap is defined
    // global costmap might be undefined
    if (!global_map_initialized_) {
      global_map_ = latest_costmap_;
    }
    // global costmap defined
    // Transform the costmap into the global frame using the robot’s current position and orientation (grid alignment)
    for (int r = 0; r < latest_costmap_.info.height; ++r) {
      for (int c = 0; c < latest_costmap_.info.width; ++c) {
        
      }
    }

  }

  double MapMemoryCore::computeDistance()
  {
    if (!coordinates_initialized_)
    {
      return 0;
    }

    return std::hypot(x_current - x_last, y_current - y_last);
  }
}
