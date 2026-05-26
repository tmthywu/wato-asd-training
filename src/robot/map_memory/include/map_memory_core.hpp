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
    nav_msgs::msg::OccupancyGrid getGlobalMap() const;
    nav_msgs::msg::OccupancyGrid updateMap();

  private:
    static constexpr double resolution_ = 0.05;
    static constexpr int width_ = 600;
    static constexpr int height_ = 600;
    static constexpr double distance_threshold_ = 1.5;

    rclcpp::Logger logger_;

    bool robot_pose_initialized_ = false;
    bool global_map_has_measurements_ = false;
    bool update_map_ = false;
    double last_x_ = 0.0;
    double last_y_ = 0.0;
    double current_x_ = 0.0;
    double current_y_ = 0.0;
    double theta_ = 0.0;

    nav_msgs::msg::OccupancyGrid global_map_;
    nav_msgs::msg::OccupancyGrid latest_costmap_;
    bool costmap_updated_ = false;

    void initializeGlobalMap();
    double computeDistance();
  };

}

#endif
