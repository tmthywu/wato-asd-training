#include <chrono>
#include <memory>

#include "map_memory_node.hpp"

using std::placeholders::_1;

MapMemoryNode::MapMemoryNode() : Node("map_memory"), map_memory_(robot::MapMemoryCore(this->get_logger()))
{
  costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      "/costmap", 10, std::bind(&MapMemoryNode::costmapCallback, this, _1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", 10, std::bind(&MapMemoryNode::odomCallback, this, _1));

  map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("/map", 10);

  timer_ = this->create_wall_timer(
      std::chrono::milliseconds(1000), std::bind(&MapMemoryNode::timerCallback, this));
}

void MapMemoryNode::costmapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr costmap)
{
  RCLCPP_INFO(this->get_logger(), "I heard: %s", costmap->header.frame_id.c_str());
  map_memory_.updateLatestCostmap(costmap);
}

void MapMemoryNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr odom)
{
  RCLCPP_INFO(this->get_logger(), "I %s heard: %s", odom->header.frame_id.c_str(), odom->child_frame_id.c_str());
  map_memory_.updateRobotPosition(odom);
}

void MapMemoryNode::timerCallback()
{
  if (map_memory_.shouldAndCanUpdateMap())
  {
    nav_msgs::msg::OccupancyGrid global_map = map_memory_.updateMap();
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
