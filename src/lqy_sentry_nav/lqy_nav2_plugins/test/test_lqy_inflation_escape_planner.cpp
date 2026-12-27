// Copyright 2026 Sentry Navigation Contributors
// Licensed under the Apache License, Version 2.0.

#include <memory>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_core/exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "lqy_nav2_plugins/planners/lqy_inflation_escape_planner.hpp"

class InflationEscapePlannerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("plugins", std::vector<std::string>{}),
      rclcpp::Parameter("robot_radius", 0.32),
      rclcpp::Parameter("global_frame", "map"),
      rclcpp::Parameter("robot_base_frame", "base_link"),
      rclcpp::Parameter("track_unknown_space", false)});
    costmap_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(options);
    ASSERT_EQ(costmap_->on_configure(rclcpp_lifecycle::State()),
      nav2_util::CallbackReturn::SUCCESS);
    map_ = costmap_->getCostmap();
    map_->resizeMap(80, 40, .05, 0, 0);
    // A narrow corridor may have only soft inflation costs along its center.
    for (unsigned int y = 0; y < 40; ++y) {
      for (unsigned int x = 0; x < 80; ++x) {
        map_->setCost(x, y, y < 10 || y > 29 ? nav2_costmap_2d::LETHAL_OBSTACLE : 200);
      }
    }
    map_->setCost(10, 20, nav2_costmap_2d::FREE_SPACE);
    node_ = std::make_shared<nav2_util::LifecycleNode>("planner_integration_test");
    buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    planner_.configure(node_, "GridBased", buffer_, costmap_);
  }

  void TearDown() override
  {
    planner_.cleanup();
    costmap_->on_cleanup(rclcpp_lifecycle::State());
  }

  geometry_msgs::msg::PoseStamped pose(unsigned int x, unsigned int y)
  {
    geometry_msgs::msg::PoseStamped p;
    p.header.frame_id = "map";
    map_->mapToWorld(x, y, p.pose.position.x, p.pose.position.y);
    p.pose.orientation.w = 1.;
    return p;
  }

  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_;
  nav2_costmap_2d::Costmap2D * map_;
  nav2_util::LifecycleNode::SharedPtr node_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  lqy_nav2_plugins::InflationEscapePlanner planner_;
};

TEST_F(InflationEscapePlannerTest, TraversableInflatedGoalIsKeptExactly)
{
  const auto goal = pose(65, 20);
  auto path = planner_.createPlan(pose(10, 20), goal);
  ASSERT_FALSE(path.poses.empty());
  EXPECT_NEAR(path.poses.back().pose.position.x, goal.pose.position.x, .025);
  EXPECT_NEAR(path.poses.back().pose.position.y, goal.pose.position.y, .025);
}

TEST_F(InflationEscapePlannerTest, CollidingGoalFailsWithoutProjection)
{
  map_->setCost(65, 20, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_THROW(planner_.createPlan(pose(10, 20), pose(65, 20)), nav2_core::PlannerException);
}

TEST_F(InflationEscapePlannerTest, RealObstacleWallIsNeverBypassed)
{
  ASSERT_FALSE(planner_.createPlan(pose(10, 20), pose(65, 20)).poses.empty());
  for (unsigned int y = 0; y < 40; ++y) {
    map_->setCost(40, y, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  EXPECT_THROW(planner_.createPlan(pose(10, 20), pose(65, 20)), nav2_core::PlannerException);
}
