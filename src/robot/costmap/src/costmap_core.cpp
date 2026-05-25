#include "costmap_core.hpp"

#include <cmath>

namespace robot
{

CostmapCore::CostmapCore(const rclcpp::Logger& logger) : logger_(logger) {}

nav_msgs::msg::OccupancyGrid CostmapCore::scanToCostmap(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    initializeCostmap();

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
        double angle = scan->angle_min + i * scan->angle_increment;
        double range = scan->ranges[i];
        if (range < scan->range_max && range > scan->range_min) {
            // Calculate grid coordinates
            int x_grid, y_grid;
            convertToGrid(range, angle, x_grid, y_grid);
            markObstacle(x_grid, y_grid);
        }
    }

    nav_msgs::msg::OccupancyGrid grid = createOccupancyGrid(scan);
    return grid;
}

void CostmapCore::initializeCostmap() {
    resolution_ = 0.05;
    size_ = 600;
    grid_2d_.assign(size_ * size_, -1);
    origin_.position.x = -size_ / 2.0 * resolution_;
    origin_.position.y = -size_ / 2.0 * resolution_;
}

void CostmapCore::convertToGrid(double range, double angle, int& x_grid, int& y_grid) {
    x_grid = (range * cos(angle) - origin_.position.x) / resolution_;
    y_grid = (range * sin(angle) - origin_.position.y) / resolution_;
}

void CostmapCore::markObstacle(int x_grid, int y_grid) {
    if (x_grid >= 0 && x_grid < size_ && y_grid >= 0 && y_grid < size_) {
        grid_2d_.at(y_grid * size_ + x_grid) = 100;
    }
}


nav_msgs::msg::OccupancyGrid CostmapCore::createOccupancyGrid(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
    nav_msgs::msg::OccupancyGrid grid;
    grid.header = scan->header;
    grid.info.resolution = resolution_;
    grid.info.width = size_;
    grid.info.height = size_;
    grid.info.origin = origin_;
    grid.data = grid_2d_;
    return grid;
}



}