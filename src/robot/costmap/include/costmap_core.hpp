#ifndef COSTMAP_CORE_HPP_
#define COSTMAP_CORE_HPP_

#include <cstdint>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace robot
{

class CostmapCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    explicit CostmapCore(const rclcpp::Logger& logger);

    nav_msgs::msg::OccupancyGrid scanToCostmap(const sensor_msgs::msg::LaserScan::SharedPtr scan);
    void updateOrigin(geometry_msgs::msg::Pose pose);

  private:
    rclcpp::Logger logger_;

    double resolution_;
    int size_;
    std::vector<int8_t> grid_2d_;
    geometry_msgs::msg::Pose origin_;
    double inflation_radius_;
    double max_cost_;


    void initializeCostmap();
    void convertToGrid(double range, double angle, int& x_grid, int& y_grid);
    void markObstacle(int x_grid, int y_grid);
    void inflateObstacles();
    nav_msgs::msg::OccupancyGrid createOccupancyGrid(const sensor_msgs::msg::LaserScan::SharedPtr scan);
};

}  

#endif  