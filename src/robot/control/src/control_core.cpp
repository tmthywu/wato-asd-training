#include "control_core.hpp"

#include <cmath>

namespace robot
{

ControlCore::ControlCore(const rclcpp::Logger& logger) 
  : logger_(logger) {}

bool ControlCore::goalReached(
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::Pose & robot_pose) const
{
  if (path.poses.empty()) {
    return false;
  }

  const geometry_msgs::msg::Point & goal = path.poses.back().pose.position;
  return computeDistance(goal, robot_pose.position) <= kGoalTolerance;
}

std::optional<geometry_msgs::msg::PoseStamped> ControlCore::findLookaheadPoint(
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::Pose & robot_pose) const
{
  if (path.poses.empty()) {
    return std::nullopt;
  }

  const std::size_t closest_index = findClosestPoseIndex(path, robot_pose);
  for (std::size_t i = closest_index; i < path.poses.size(); ++i) {
    const geometry_msgs::msg::PoseStamped & pose = path.poses[i];
    if (computeDistance(pose.pose.position, robot_pose.position) >= kLookaheadDistance) {
      return pose;
    }
  }

  return path.poses.back();
}

geometry_msgs::msg::Twist ControlCore::computeVelocity(
  const geometry_msgs::msg::Pose & robot_pose,
  const geometry_msgs::msg::PoseStamped & target) const
{
  geometry_msgs::msg::Twist cmd_vel;
  const double yaw = extractYaw(robot_pose.orientation);
  const double dx = target.pose.position.x - robot_pose.position.x;
  const double dy = target.pose.position.y - robot_pose.position.y;

  const double target_y_robot_frame = -std::sin(yaw) * dx + std::cos(yaw) * dy;
  const double curvature =
    (2.0 * target_y_robot_frame) / (kLookaheadDistance * kLookaheadDistance);

  cmd_vel.linear.x = kLinearSpeed;
  cmd_vel.angular.z = kLinearSpeed * curvature;
  return cmd_vel;
}

geometry_msgs::msg::Twist ControlCore::stopCommand() const
{
  return geometry_msgs::msg::Twist();
}

double ControlCore::computeDistance(
  const geometry_msgs::msg::Point & a,
  const geometry_msgs::msg::Point & b) const
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

std::size_t ControlCore::findClosestPoseIndex(
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::Pose & robot_pose) const
{
  std::size_t closest_index = 0;
  double closest_distance = computeDistance(path.poses.front().pose.position, robot_pose.position);

  for (std::size_t i = 1; i < path.poses.size(); ++i) {
    const double distance = computeDistance(path.poses[i].pose.position, robot_pose.position);
    if (distance < closest_distance) {
      closest_distance = distance;
      closest_index = i;
    }
  }

  return closest_index;
}

double ControlCore::extractYaw(const geometry_msgs::msg::Quaternion & quat) const
{
  const double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
  const double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  
