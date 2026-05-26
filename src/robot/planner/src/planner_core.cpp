#include "planner_core.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <queue>
#include <unordered_set>

namespace robot
{

CellIndex::CellIndex(int xx, int yy) : x(xx), y(yy) {}

CellIndex::CellIndex() : x(0), y(0) {}

bool CellIndex::operator==(const CellIndex & other) const
{
  return x == other.x && y == other.y;
}

bool CellIndex::operator!=(const CellIndex & other) const
{
  return x != other.x || y != other.y;
}

std::size_t CellIndexHash::operator()(const CellIndex & idx) const
{
  return std::hash<int>()(idx.x) ^ (std::hash<int>()(idx.y) << 1);
}

AStarNode::AStarNode(CellIndex idx, double f) : index(idx), f_score(f) {}

bool CompareF::operator()(const AStarNode & a, const AStarNode & b) const
{
  return a.f_score > b.f_score;
}

PlannerCore::PlannerCore(const rclcpp::Logger& logger)
: logger_(logger) {}

bool PlannerCore::PlanResult::succeeded() const
{
  return status == PlanStatus::kSuccess;
}

PlannerCore::PlanResult PlannerCore::planPath(
  const nav_msgs::msg::OccupancyGrid & map,
  const geometry_msgs::msg::Point & start,
  const geometry_msgs::msg::Point & goal) const
{
  PlanResult result;

  if (!isValidMap(map)) {
    result.status = PlanStatus::kInvalidMap;
    return result;
  }

  CellIndex start_cell;
  if (!worldToCell(map, start, start_cell)) {
    result.status = PlanStatus::kStartOutOfBounds;
    return result;
  }

  CellIndex goal_cell;
  if (!worldToCell(map, goal, goal_cell)) {
    result.status = PlanStatus::kGoalOutOfBounds;
    return result;
  }

  if (isBlocked(map, start_cell) &&
    !findNearestFreeCell(map, start_cell, kStartRecoveryRadiusCells, start_cell)) {
    result.status = PlanStatus::kStartBlocked;
    return result;
  }

  if (isBlocked(map, goal_cell) &&
    !findNearestFreeCell(map, goal_cell, kGoalRecoveryRadiusCells, goal_cell)) {
    result.status = PlanStatus::kGoalBlocked;
    return result;
  }

  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareF> open_set;
  std::unordered_map<CellIndex, CellIndex, CellIndexHash> came_from;
  std::unordered_map<CellIndex, double, CellIndexHash> g_score;
  std::unordered_set<CellIndex, CellIndexHash> closed_set;

  g_score[start_cell] = 0.0;
  open_set.emplace(start_cell, heuristic(start_cell, goal_cell));

  while (!open_set.empty()) {
    const CellIndex current = open_set.top().index;
    open_set.pop();

    if (closed_set.count(current) > 0) {
      continue;
    }

    if (current == goal_cell) {
      const std::vector<CellIndex> cells = reconstructPath(came_from, start_cell, goal_cell);
      result.waypoints.reserve(cells.size());
      for (const CellIndex & cell : cells) {
        result.waypoints.push_back(cellToWorld(map, cell));
      }
      result.status = PlanStatus::kSuccess;
      return result;
    }

    closed_set.insert(current);

    const double current_g = g_score[current];
    for (const CellIndex & neighbor : neighbors(map, current)) {
      if (closed_set.count(neighbor) > 0) {
        continue;
      }

      const double tentative_g = current_g + movementCost(map, current, neighbor);
      const auto previous_g = g_score.find(neighbor);
      if (previous_g == g_score.end() || tentative_g < previous_g->second) {
        came_from[neighbor] = current;
        g_score[neighbor] = tentative_g;
        open_set.emplace(neighbor, tentative_g + heuristic(neighbor, goal_cell));
      }
    }
  }

  result.status = PlanStatus::kNoPath;
  return result;
}

bool PlannerCore::isValidMap(const nav_msgs::msg::OccupancyGrid & map) const
{
  const auto expected_size =
    static_cast<std::size_t>(map.info.width) * static_cast<std::size_t>(map.info.height);

  return map.info.resolution > 0.0 &&
         map.info.width > 0 &&
         map.info.height > 0 &&
         map.data.size() == expected_size;
}

bool PlannerCore::worldToCell(
  const nav_msgs::msg::OccupancyGrid & map,
  const geometry_msgs::msg::Point & point,
  CellIndex & cell) const
{
  if (!std::isfinite(point.x) || !std::isfinite(point.y)) {
    return false;
  }

  const double origin_x = map.info.origin.position.x;
  const double origin_y = map.info.origin.position.y;
  const double resolution = map.info.resolution;

  cell.x = static_cast<int>(std::floor((point.x - origin_x) / resolution));
  cell.y = static_cast<int>(std::floor((point.y - origin_y) / resolution));

  return isInBounds(map, cell);
}

geometry_msgs::msg::Point PlannerCore::cellToWorld(
  const nav_msgs::msg::OccupancyGrid & map,
  const CellIndex & cell) const
{
  geometry_msgs::msg::Point point;
  point.x = map.info.origin.position.x + (static_cast<double>(cell.x) + 0.5) * map.info.resolution;
  point.y = map.info.origin.position.y + (static_cast<double>(cell.y) + 0.5) * map.info.resolution;
  point.z = 0.0;
  return point;
}

bool PlannerCore::isInBounds(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & cell) const
{
  return cell.x >= 0 &&
         cell.y >= 0 &&
         cell.x < static_cast<int>(map.info.width) &&
         cell.y < static_cast<int>(map.info.height);
}

bool PlannerCore::isBlocked(const nav_msgs::msg::OccupancyGrid & map, const CellIndex & cell) const
{
  if (!isInBounds(map, cell)) {
    return true;
  }

  return map.data[flattenIndex(map, cell)] >= kOccupiedThreshold;
}

bool PlannerCore::findNearestFreeCell(
  const nav_msgs::msg::OccupancyGrid & map,
  const CellIndex & origin,
  int max_radius,
  CellIndex & free_cell) const
{
  for (int radius = 1; radius <= max_radius; ++radius) {
    for (int dy = -radius; dy <= radius; ++dy) {
      for (int dx = -radius; dx <= radius; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }

        const CellIndex candidate(origin.x + dx, origin.y + dy);
        if (isInBounds(map, candidate) && !isBlocked(map, candidate)) {
          free_cell = candidate;
          return true;
        }
      }
    }
  }

  return false;
}

std::size_t PlannerCore::flattenIndex(
  const nav_msgs::msg::OccupancyGrid & map,
  const CellIndex & cell) const
{
  return static_cast<std::size_t>(cell.y) * static_cast<std::size_t>(map.info.width) +
         static_cast<std::size_t>(cell.x);
}

double PlannerCore::heuristic(const CellIndex & from, const CellIndex & to) const
{
  const int dx = std::abs(from.x - to.x);
  const int dy = std::abs(from.y - to.y);
  const int min_delta = std::min(dx, dy);
  const int max_delta = std::max(dx, dy);
  return static_cast<double>(max_delta) + (std::sqrt(2.0) - 1.0) * min_delta;
}

double PlannerCore::movementCost(
  const nav_msgs::msg::OccupancyGrid & map,
  const CellIndex & from,
  const CellIndex & to) const
{
  double cost = 1.0;
  if (from.x != to.x && from.y != to.y) {
    cost = std::sqrt(2.0);
  }

  return cost + clearancePenalty(map, to);
}

double PlannerCore::clearancePenalty(
  const nav_msgs::msg::OccupancyGrid & map,
  const CellIndex & cell) const
{
  double penalty = 0.0;
  for (int dy = -kClearancePenaltyRadiusCells; dy <= kClearancePenaltyRadiusCells; ++dy) {
    for (int dx = -kClearancePenaltyRadiusCells; dx <= kClearancePenaltyRadiusCells; ++dx) {
      if (dx == 0 && dy == 0) {
        continue;
      }

      const double distance_cells = std::hypot(static_cast<double>(dx), static_cast<double>(dy));
      if (distance_cells > kClearancePenaltyRadiusCells) {
        continue;
      }

      const CellIndex nearby(cell.x + dx, cell.y + dy);
      if (!isBlocked(map, nearby)) {
        continue;
      }

      const double nearby_penalty =
        kClearancePenaltyScale *
        (static_cast<double>(kClearancePenaltyRadiusCells) + 1.0 - distance_cells);
      penalty = std::max(penalty, nearby_penalty);
    }
  }

  return penalty;
}

std::vector<CellIndex> PlannerCore::neighbors(
  const nav_msgs::msg::OccupancyGrid & map,
  const CellIndex & cell) const
{
  static const std::vector<CellIndex> offsets = {
    CellIndex(-1, -1), CellIndex(0, -1), CellIndex(1, -1),
    CellIndex(-1, 0),                    CellIndex(1, 0),
    CellIndex(-1, 1),  CellIndex(0, 1),  CellIndex(1, 1)
  };

  std::vector<CellIndex> result;
  result.reserve(offsets.size());

  for (const CellIndex & offset : offsets) {
    const CellIndex candidate(cell.x + offset.x, cell.y + offset.y);
    if (!isInBounds(map, candidate) || isBlocked(map, candidate)) {
      continue;
    }

    const bool is_diagonal = offset.x != 0 && offset.y != 0;
    if (is_diagonal) {
      const CellIndex adjacent_x(cell.x + offset.x, cell.y);
      const CellIndex adjacent_y(cell.x, cell.y + offset.y);
      if (isBlocked(map, adjacent_x) || isBlocked(map, adjacent_y)) {
        continue;
      }
    }

    result.push_back(candidate);
  }

  return result;
}

std::vector<CellIndex> PlannerCore::reconstructPath(
  const std::unordered_map<CellIndex, CellIndex, CellIndexHash> & came_from,
  const CellIndex & start,
  const CellIndex & goal) const
{
  std::vector<CellIndex> path;
  CellIndex current = goal;
  path.push_back(current);

  while (current != start) {
    const auto parent = came_from.find(current);
    if (parent == came_from.end()) {
      return {};
    }

    current = parent->second;
    path.push_back(current);
  }

  std::reverse(path.begin(), path.end());
  return path;
}

}
