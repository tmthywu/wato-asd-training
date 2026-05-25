#include <chrono>
#include <memory>

#include "costmap_node.hpp"
#include "costmap_core.hpp"

using std::placeholders::_1;

CostmapNode::CostmapNode() : Node("costmap"), costmap_(robot::CostmapCore(this->get_logger())) {
  laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/lidar", 10, std::bind(&CostmapNode::laserCallback, this, _1));
  costmap_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/test_topic", 10);

  // timer_ = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&CostmapNode::publishMessage, this));
}

void CostmapNode::publishMessage(const nav_msgs::msg::OccupancyGrid &costmap) {
  costmap_pub_->publish(costmap);
}

void CostmapNode::laserCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan) {
  nav_msgs::msg::OccupancyGrid message = costmap_.scanToCostmap(scan);
  // RCLCPP_INFO(this->get_logger(), "Publishing: '%f %f %f'", message.info.origin.position.x, message.info.origin.position.y, message.info.origin.position.z);
  publishMessage(message);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CostmapNode>());
  rclcpp::shutdown();
  return 0;
}