#ifndef MAP_MEMORY_CORE_HPP_
#define MAP_MEMORY_CORE_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace robot
{

  class MapMemoryCore
  {
  public:
    explicit MapMemoryCore(const rclcpp::Logger &logger);

    void resetCoordinateInitialization();
    void updateRobotPosition(const nav_msgs::msg::Odometry::SharedPtr odom);

    bool shouldAndCanUpdateMap();
    void updateLatestCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr costmap);
    nav_msgs::msg::OccupancyGrid updateMap();

  private:
    rclcpp::Logger logger_;

    bool coordinates_initialized_ = false;
    double distance_threshold_ = 1.5;
    double x_last;
    double y_last;
    double x_current;
    double y_current;

    bool global_map_initialized_ = false;
    nav_msgs::msg::OccupancyGrid global_map_;
    nav_msgs::msg::OccupancyGrid latest_costmap_;
    bool costmap_updated_ = false;

    double computeDistance();
  };

}

#endif
