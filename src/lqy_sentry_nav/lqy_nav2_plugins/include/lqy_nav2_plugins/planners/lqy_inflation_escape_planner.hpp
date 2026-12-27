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

#ifndef LQY_NAV2_PLUGINS__PLANNERS__LQY_INFLATION_ESCAPE_PLANNER_HPP_
#define LQY_NAV2_PLUGINS__PLANNERS__LQY_INFLATION_ESCAPE_PLANNER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"

namespace lqy_nav2_plugins
{

class InflationEscapePlanner : public nav2_core::GlobalPlanner
{
public:
  InflationEscapePlanner() = default;
  ~InflationEscapePlanner() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Clock::SharedPtr clock_;
  double clearance_, cost_weight_;
};

}  // namespace lqy_nav2_plugins

#endif  // LQY_NAV2_PLUGINS__PLANNERS__LQY_INFLATION_ESCAPE_PLANNER_HPP_
