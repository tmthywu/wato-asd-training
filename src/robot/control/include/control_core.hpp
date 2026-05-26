#ifndef CONTROL_CORE_HPP_
#define CONTROL_CORE_HPP_

#include <cstddef>
#include <optional>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robot
{

class ControlCore {
  public:
    // Constructor, we pass in the node's RCLCPP logger to enable logging to terminal
    explicit ControlCore(const rclcpp::Logger& logger);

    bool goalReached(
      const nav_msgs::msg::Path & path,
      const geometry_msgs::msg::Pose & robot_pose) const;
    std::optional<geometry_msgs::msg::PoseStamped> findLookaheadPoint(
      const nav_msgs::msg::Path & path,
      const geometry_msgs::msg::Pose & robot_pose) const;
    geometry_msgs::msg::Twist computeVelocity(
      const geometry_msgs::msg::Pose & robot_pose,
      const geometry_msgs::msg::PoseStamped & target) const;
    geometry_msgs::msg::Twist stopCommand() const;
  
  private:
    static constexpr double kLookaheadDistance = 1.0;
    static constexpr double kGoalTolerance = 0.1;
    static constexpr double kLinearSpeed = 0.75;

    rclcpp::Logger logger_;

    double computeDistance(
      const geometry_msgs::msg::Point & a,
      const geometry_msgs::msg::Point & b) const;
    std::size_t findClosestPoseIndex(
      const nav_msgs::msg::Path & path,
      const geometry_msgs::msg::Pose & robot_pose) const;
    double extractYaw(const geometry_msgs::msg::Quaternion & quat) const;
};

} 

#endif 
