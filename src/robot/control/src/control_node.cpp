#include "control_node.hpp"

#include <chrono>
#include <functional>
#include <memory>

ControlNode::ControlNode(): Node("control"), control_(robot::ControlCore(this->get_logger()))
{
  path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
    "/path", 10, std::bind(&ControlNode::pathCallback, this, std::placeholders::_1));
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/odom/filtered", 10, std::bind(&ControlNode::odomCallback, this, std::placeholders::_1));

  cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100), std::bind(&ControlNode::timerCallback, this));
}

void ControlNode::pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  current_path_ = *msg;
  has_path_ = true;
}

void ControlNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  robot_pose_ = msg->pose.pose;
  has_odom_ = true;
}

void ControlNode::timerCallback()
{
  if (!has_path_ || !has_odom_) {
    return;
  }

  if (current_path_.poses.empty()) {
    cmd_vel_pub_->publish(control_.stopCommand());
    return;
  }

  if (control_.goalReached(current_path_, robot_pose_)) {
    cmd_vel_pub_->publish(control_.stopCommand());
    return;
  }

  const auto lookahead_point = control_.findLookaheadPoint(current_path_, robot_pose_);
  if (!lookahead_point) {
    cmd_vel_pub_->publish(control_.stopCommand());
    return;
  }

  cmd_vel_pub_->publish(control_.computeVelocity(robot_pose_, *lookahead_point));
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControlNode>());
  rclcpp::shutdown();
  return 0;
}
