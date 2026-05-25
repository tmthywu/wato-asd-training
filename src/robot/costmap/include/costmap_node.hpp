#ifndef COSTMAP_NODE_HPP_
#define COSTMAP_NODE_HPP_

#include "costmap_core.hpp"
#include "rclcpp/rclcpp.hpp"

class CostmapNode : public rclcpp::Node
{
public:
  CostmapNode();

  void publishMessage(const nav_msgs::msg::OccupancyGrid &costmap);
  void laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);

private:
  robot::CostmapCore costmap_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
};

#endif