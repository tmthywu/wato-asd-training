#ifndef PLANNER_NODE_HPP_
#define PLANNER_NODE_HPP_

#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

#include "planner_core.hpp"

class PlannerNode : public rclcpp::Node {
  public:
    PlannerNode();

  private:
    enum class State
    {
      kWaitingForGoal,
      kWaitingForRobotToReachGoal
    };

    static constexpr double kGoalReachedDistance = 0.5;

    robot::PlannerCore planner_;
    State state_ = State::kWaitingForGoal;

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    nav_msgs::msg::OccupancyGrid current_map_;
    geometry_msgs::msg::PointStamped goal_;
    geometry_msgs::msg::Pose robot_pose_;

    bool has_map_ = false;
    bool has_goal_ = false;
    bool has_odom_ = false;

    void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
    void goalCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg);
    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void timerCallback();

    bool inputsReady() const;
    bool goalReached() const;
    void tryPlanAndPublish();
    void publishPath(const std::vector<geometry_msgs::msg::Point> & waypoints);
    std::string pathFrameId() const;
    std::string planStatusToString(robot::PlannerCore::PlanStatus status) const;
};

#endif 
