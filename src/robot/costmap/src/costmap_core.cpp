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

    inflateObstacles();

    nav_msgs::msg::OccupancyGrid grid = createOccupancyGrid(scan);
    return grid;
}

void CostmapCore::initializeCostmap() {
    resolution_ = 0.05;
    size_ = 600;
    grid_2d_.assign(size_ * size_, -1);
    origin_.position.x = -size_ / 2.0 * resolution_;
    origin_.position.y = -size_ / 2.0 * resolution_;
    inflation_radius_ = 1.0;
    max_cost_ = 100.0;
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

void CostmapCore::inflateObstacles() {
    int inflation_radius_cells = std::ceil(inflation_radius_ / resolution_);

    std::vector<std::pair<int, int>> obstacle_cells;
    for (int y = 0; y < size_; ++y) {
        for (int x = 0; x < size_; ++x) {
            if (grid_2d_[y * size_ + x] == 100) {
                obstacle_cells.push_back({x, y});
            }
        }
    }

    for (const auto& obs : obstacle_cells) {
        int ox = obs.first;
        int oy = obs.second;

        for (int dy = -inflation_radius_cells; dy <= inflation_radius_cells; ++dy) {
            for (int dx = -inflation_radius_cells; dx <= inflation_radius_cells; ++dx) {
                int nx = ox + dx;
                int ny = oy + dy;

                if (nx >= 0 && nx < size_ && ny >= 0 && ny < size_) {
                    double distance = std::hypot(dx, dy) * resolution_;
                    if (distance <= inflation_radius_) {
                        int8_t cost = static_cast<int8_t>(max_cost_ * (1.0 - (distance / inflation_radius_)));
                        int index = ny * size_ + nx;
                        if (cost > grid_2d_[index]) {
                            grid_2d_[index] = cost;
                        }
                    }
                }
            }
        }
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