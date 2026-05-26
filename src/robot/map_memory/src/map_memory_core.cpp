#include "map_memory_core.hpp"

#include <algorithm>
#include <cstddef>
#include <cmath>

#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"

namespace robot
{

  MapMemoryCore::MapMemoryCore(const rclcpp::Logger &logger)
      : logger_(logger)
  {
    initializeGlobalMap();
  }

  void MapMemoryCore::resetCoordinateInitialization()
  {
    last_x_ = current_x_;
    last_y_ = current_y_;
    global_map_has_measurements_ = true;
    update_map_ = false;
    costmap_updated_ = false;
  }

  void MapMemoryCore::updateRobotPosition(const nav_msgs::msg::Odometry::SharedPtr odom)
  {
    const double current_x = odom->pose.pose.position.x;
    const double current_y = odom->pose.pose.position.y;

    if (!std::isfinite(current_x) || !std::isfinite(current_y))
    {
      return;
    }

    current_x_ = current_x;
    current_y_ = current_y;

    const auto &q_msg = odom->pose.pose.orientation;
    tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
    if (q.length2() > 0.0)
    {
      tf2::Matrix3x3 rotation_matrix(q);
      double roll;
      double pitch;
      double yaw;
      rotation_matrix.getRPY(roll, pitch, yaw);
      if (std::isfinite(yaw))
      {
        theta_ = yaw;
      }
    }

    if (!robot_pose_initialized_)
    {
      last_x_ = current_x_;
      last_y_ = current_y_;
      robot_pose_initialized_ = true;
      update_map_ = true;
      return;
    }

    if (!global_map_has_measurements_)
    {
      update_map_ = true;
      return;
    }

    update_map_ = computeDistance() >= distance_threshold_;
  }

  bool MapMemoryCore::shouldAndCanUpdateMap()
  {
    const auto expected_size =
        static_cast<std::size_t>(latest_costmap_.info.width) * latest_costmap_.info.height;
    return update_map_ && costmap_updated_ && robot_pose_initialized_ &&
           latest_costmap_.info.resolution > 0.0 &&
           latest_costmap_.info.width > 0 && latest_costmap_.info.height > 0 &&
           latest_costmap_.data.size() == expected_size;
  }

  void MapMemoryCore::updateLatestCostmap(const nav_msgs::msg::OccupancyGrid::SharedPtr costmap)
  {
    latest_costmap_ = *costmap;
    costmap_updated_ = true;
    update_map_ = true;
  }

  nav_msgs::msg::OccupancyGrid MapMemoryCore::getGlobalMap() const
  {
    return global_map_;
  }

  nav_msgs::msg::OccupancyGrid MapMemoryCore::updateMap()
  {
    if (!shouldAndCanUpdateMap())
    {
      return global_map_;
    }

    const double local_resolution = latest_costmap_.info.resolution;
    const int local_width = static_cast<int>(latest_costmap_.info.width);
    const int local_height = static_cast<int>(latest_costmap_.info.height);
    const double local_origin_x = latest_costmap_.info.origin.position.x;
    const double local_origin_y = latest_costmap_.info.origin.position.y;

    const double global_resolution = global_map_.info.resolution;
    const double global_origin_x = global_map_.info.origin.position.x;
    const double global_origin_y = global_map_.info.origin.position.y;
    const int global_width = static_cast<int>(global_map_.info.width);
    const int global_height = static_cast<int>(global_map_.info.height);

    const double cos_theta = std::cos(theta_);
    const double sin_theta = std::sin(theta_);

    for (int y = 0; y < local_height; ++y)
    {
      for (int x = 0; x < local_width; ++x)
      {
        const int local_index = y * local_width + x;
        const int8_t local_cost = latest_costmap_.data[local_index];
        if (local_cost <= 0)
        {
          continue;
        }

        const double local_x = local_origin_x + (static_cast<double>(x) + 0.5) * local_resolution;
        const double local_y = local_origin_y + (static_cast<double>(y) + 0.5) * local_resolution;

        const double global_x = current_x_ + local_x * cos_theta - local_y * sin_theta;
        const double global_y = current_y_ + local_x * sin_theta + local_y * cos_theta;

        const int global_grid_x =
            static_cast<int>(std::floor((global_x - global_origin_x) / global_resolution));
        const int global_grid_y =
            static_cast<int>(std::floor((global_y - global_origin_y) / global_resolution));

        if (global_grid_x < 0 || global_grid_x >= global_width ||
            global_grid_y < 0 || global_grid_y >= global_height)
        {
          continue;
        }

        int8_t &global_cost = global_map_.data[global_grid_y * global_width + global_grid_x];
        global_cost = std::max(global_cost, local_cost);
      }
    }

    return global_map_;
  }

  void MapMemoryCore::initializeGlobalMap()
  {
    global_map_ = nav_msgs::msg::OccupancyGrid();
    global_map_.header.frame_id = "sim_world";
    global_map_.info.resolution = resolution_;
    global_map_.info.width = width_;
    global_map_.info.height = height_;
    global_map_.info.origin.position.x = -width_ * resolution_ / 2.0;
    global_map_.info.origin.position.y = -height_ * resolution_ / 2.0;
    global_map_.info.origin.position.z = 0.0;
    global_map_.info.origin.orientation.w = 1.0;
    global_map_.data.assign(width_ * height_, 0);
  }

  double MapMemoryCore::computeDistance()
  {
    if (!robot_pose_initialized_)
    {
      return 0.0;
    }

    return std::hypot(current_x_ - last_x_, current_y_ - last_y_);
  }
}
