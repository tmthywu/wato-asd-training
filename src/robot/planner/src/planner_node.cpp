#include "planner_node.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"

PlannerNode::PlannerNode()
: Node("planner"), planner_(robot::PlannerCore(this->get_logger()))
{
  map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
    "/map", 10, std::bind(&PlannerNode::mapCallback, this, std::placeholders::_1));
  goal_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
    "/goal_point", 10, std::bind(&PlannerNode::goalCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&PlannerNode::odomCallback, this, std::placeholders::_1));

  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(500), std::bind(&PlannerNode::timerCallback, this));
}

void PlannerNode::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  current_map_ = *msg;
  has_map_ = true;

  if (state_ == State::kWaitingForRobotToReachGoal) {
    tryPlanAndPublish();
  }
}

void PlannerNode::goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg)
{
  goal_ = *msg;
  has_goal_ = true;
  state_ = State::kWaitingForRobotToReachGoal;

  tryPlanAndPublish();
}

void PlannerNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_pose_ = msg->pose.pose;
  has_odom_ = true;
}

void PlannerNode::timerCallback()
{
  if (state_ != State::kWaitingForRobotToReachGoal) {
    return;
  }

  if (goalReached()) {
    RCLCPP_INFO(this->get_logger(), "Goal reached");
    state_ = State::kWaitingForGoal;
    has_goal_ = false;
    publishPath({});
    return;
  }

  tryPlanAndPublish();
}

bool PlannerNode::inputsReady() const
{
  return has_map_ && has_goal_ && has_odom_;
}

bool PlannerNode::goalReached() const
{
  if (!has_goal_ || !has_odom_) {
    return false;
  }

  const double dx = goal_.point.x - robot_pose_.position.x;
  const double dy = goal_.point.y - robot_pose_.position.y;
  return std::hypot(dx, dy) <= kGoalReachedDistance;
}

void PlannerNode::tryPlanAndPublish()
{
  if (!inputsReady()) {
    RCLCPP_DEBUG(this->get_logger(), "Waiting for map, goal, and odometry before planning");
    return;
  }

  const robot::PlannerCore::PlanResult result =
    planner_.planPath(current_map_, robot_pose_.position, goal_.point);

  if (result.succeeded()) {
    publishPath(result.waypoints);
    return;
  }

  if (result.status == robot::PlannerCore::PlanStatus::kGoalOutOfBounds) {
    RCLCPP_WARN(this->get_logger(), "Goal is outside the map; not publishing a path");
    return;
  }

  RCLCPP_WARN(
    this->get_logger(), "Planner could not publish a path: %s",
    planStatusToString(result.status).c_str());
  publishPath({});
}

void PlannerNode::publishPath(const std::vector<geometry_msgs::msg::Point> & waypoints)
{
  nav_msgs::msg::Path path;
  path.header.stamp = this->get_clock()->now();
  path.header.frame_id = pathFrameId();

  path.poses.reserve(waypoints.size());
  for (const geometry_msgs::msg::Point & waypoint : waypoints) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position = waypoint;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }

  path_pub_->publish(path);
}

std::string PlannerNode::pathFrameId() const
{
  if (!current_map_.header.frame_id.empty()) {
    return current_map_.header.frame_id;
  }

  return "map";
}

std::string PlannerNode::planStatusToString(robot::PlannerCore::PlanStatus status) const
{
  switch (status) {
    case robot::PlannerCore::PlanStatus::kSuccess:
      return "success";
    case robot::PlannerCore::PlanStatus::kInvalidMap:
      return "invalid map";
    case robot::PlannerCore::PlanStatus::kStartOutOfBounds:
      return "start is outside the map";
    case robot::PlannerCore::PlanStatus::kGoalOutOfBounds:
      return "goal is outside the map";
    case robot::PlannerCore::PlanStatus::kStartBlocked:
      return "start is blocked";
    case robot::PlannerCore::PlanStatus::kGoalBlocked:
      return "goal is blocked";
    case robot::PlannerCore::PlanStatus::kNoPath:
      return "no path found";
  }

  return "unknown planner status";
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
