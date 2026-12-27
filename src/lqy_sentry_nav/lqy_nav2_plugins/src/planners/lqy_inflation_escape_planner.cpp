// Copyright 2026 RM071 project contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "lqy_nav2_plugins/planners/lqy_inflation_escape_planner.hpp"

#include <mutex>
#include <utility>

#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "lqy_nav2_plugins/planners/lqy_clearance_grid.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace lqy_nav2_plugins
{
void InflationEscapePlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer>, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  clock_ = node->get_clock();
  costmap_ros_ = std::move(costmap_ros);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".clearance", rclcpp::ParameterValue(0.02));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".cost_weight", rclcpp::ParameterValue(3.0));
  node->get_parameter(name + ".clearance", clearance_);
  node->get_parameter(name + ".cost_weight", cost_weight_);
  if (clearance_ < 0 || cost_weight_ < 0) {
    throw nav2_core::PlannerException("clearance and cost_weight must be non-negative");
  }
}

void InflationEscapePlanner::activate() {}
void InflationEscapePlanner::deactivate() {}
void InflationEscapePlanner::cleanup() {costmap_ros_.reset();}

nav_msgs::msg::Path InflationEscapePlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  const auto frame = costmap_ros_->getGlobalFrameID();
  if (start.header.frame_id != frame || goal.header.frame_id != frame) {
    throw nav2_core::PlannerException("Start and goal must use the global costmap frame");
  }

  auto * map = costmap_ros_->getCostmap();
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*map->getMutex());
  unsigned int sx, sy, gx, gy;
  if (!map->worldToMap(start.pose.position.x, start.pose.position.y, sx, sy)) {
    throw nav2_core::PlannerException("Start outside the global costmap");
  }
  if (!map->worldToMap(goal.pose.position.x, goal.pose.position.y, gx, gy)) {
    throw nav2_core::PlannerException("Goal outside the global costmap");
  }
  const int width = map->getSizeInCellsX();
  const double ox = map->getOriginX(), oy = map->getOriginY(), res = map->getResolution();
  const double radius = costmap_ros_->getLayeredCostmap()->getCircumscribedRadius();
  ClearanceGrid grid(width, map->getSizeInCellsY(), res, map->getCharMap(), radius + clearance_);
  lock.unlock();

  const ClearanceGrid::Point a{start.pose.position.x - ox, start.pose.position.y - oy};
  const ClearanceGrid::Point b{goal.pose.position.x - ox, goal.pose.position.y - oy};
  const auto points = grid.plan(a, b, cost_weight_);
  if (points.empty()) {
    if (grid.ray(a, 0., 1e-6).distance == 0.) {
      throw nav2_core::PlannerException("Insufficient clearance at start");
    }
    if (grid.ray(b, 0., 1e-6).distance == 0.) {
      throw nav2_core::PlannerException("Insufficient clearance at goal");
    }
    throw nav2_core::PlannerException("No connected route with chassis clearance");
  }

  nav_msgs::msg::Path path;
  path.header.frame_id = frame;
  path.header.stamp = clock_->now();
  path.poses.reserve(points.size());
  for (const auto & p : points) {
    auto pose = start;
    pose.header = path.header;
    pose.pose.position.x = ox + p.x;
    pose.pose.position.y = oy + p.y;
    path.poses.push_back(pose);
  }
  path.poses.back().pose = goal.pose;
  return path;
}
}  // namespace lqy_nav2_plugins

PLUGINLIB_EXPORT_CLASS(lqy_nav2_plugins::InflationEscapePlanner, nav2_core::GlobalPlanner)
