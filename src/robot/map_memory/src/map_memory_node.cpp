#include <chrono>
#include <functional>
#include <memory>

#include "map_memory_node.hpp"

using std::placeholders::_1;

namespace
{
constexpr int kMapPublishRateMs = 1000;
}

MapMemoryNode::MapMemoryNode() : Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger()))
{
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap", 10, std::bind(&MapMemoryNode::costmapCallback, this, _1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom/filtered", 10, std::bind(&MapMemoryNode::odomCallback, this, _1));

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(kMapPublishRateMs), std::bind(&MapMemoryNode::timerCallback, this));

  nav_msgs::msg::OccupancyGrid global_map = map_memory_.getGlobalMap();
  global_map.header.stamp = this->now();
  map_pub_->publish(global_map);
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr costmap)
{
  map_memory_.updateLatestCostmap(costmap);
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  map_memory_.updateRobotPosition(odom);
}

void MapMemoryNode::timerCallback()
{
  if (map_memory_.shouldAndCanUpdateMap())
  {
    nav_msgs::msg::OccupancyGrid global_map = map_memory_.updateMap();
    global_map.header.stamp = this->now();
    map_pub_->publish(global_map);
    map_memory_.resetCoordinateInitialization();
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapMemoryNode>());
  rclcpp::shutdown();
  return 0;
}
