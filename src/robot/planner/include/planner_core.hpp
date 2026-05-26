#ifndef PLANNER_CORE_HPP_
#define PLANNER_CORE_HPP_

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robot
{

struct CellIndex
{
  int x;
  int y;

  CellIndex(int xx, int yy);
  CellIndex();

  bool operator==(const CellIndex & other) const;
  bool operator!=(const CellIndex & other) const;
};

struct CellIndexHash
{
  std::size_t operator()(const CellIndex & idx) const;
};

struct AStarNode
{
  CellIndex index;
  double f_score;

  AStarNode(CellIndex idx, double f);
};

struct CompareF
{
  bool operator()(const AStarNode & a, const AStarNode & b) const;
};

class PlannerCore {
  public:
    explicit PlannerCore(const rclcpp::Logger& logger);

    enum class PlanStatus
    {
      kSuccess,
      kInvalidMap,
      kStartOutOfBounds,
      kGoalOutOfBounds,
      kStartBlocked,
      kGoalBlocked,
      kNoPath
    };

    struct PlanResult
    {
      PlanStatus status = PlanStatus::kNoPath;
      std::vector<geometry_msgs::msg::Point> waypoints;

      bool succeeded() const;
    };

    PlanResult planPath(
      const nav_msgs::msg::OccupancyGrid & map,
      const geometry_msgs::msg::Point & start,
      const geometry_msgs::msg::Point & goal) const;

  private:
    // Map memory stores obstacle and inflation cells as positive costs.
    static constexpr int8_t kOccupiedThreshold = 1;
    static constexpr int kClearancePenaltyRadiusCells = 6;
    static constexpr double kClearancePenaltyScale = 4.0;
    static constexpr int kStartRecoveryRadiusCells = 10;
    static constexpr int kGoalRecoveryRadiusCells = 15;

    rclcpp::Logger logger_;

    bool isValidMap(const nav_msgs::msg::OccupancyGrid & map) const;
    bool worldToCell(
      const nav_msgs::msg::OccupancyGrid & map,
      const geometry_msgs::msg::Point & point,
      CellIndex & cell) const;
    geometry_msgs::msg::Point cellToWorld(
      const nav_msgs::msg::OccupancyGrid & map,
      const CellIndex & cell) const;
    bool isInBounds(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & cell) const;
    bool isBlocked(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & cell) const;
    bool findNearestFreeCell(
      const nav_msgs::msg::OccupancyGrid & map,
      const CellIndex & origin,
      int max_radius,
      CellIndex & free_cell) const;
    std::size_t flattenIndex(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & cell) const;
    double heuristic(const CellIndex & from, const CellIndex & to) const;
    double movementCost(
      const nav_msgs::msg::OccupancyGrid & map,
      const CellIndex & from,
      const CellIndex & to) const;
    double clearancePenalty(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & cell) const;
    std::vector<CellIndex> neighbors(
      const nav_msgs::msg::OccupancyGrid & map,
      const CellIndex & cell) const;
    std::vector<CellIndex> reconstructPath(
      const std::unordered_map<CellIndex, CellIndex, CellIndexHash> & came_from,
      const CellIndex & start,
      const CellIndex & goal) const;
};

}  

#endif  
