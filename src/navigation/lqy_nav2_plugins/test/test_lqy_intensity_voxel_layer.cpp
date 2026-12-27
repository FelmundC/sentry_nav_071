// Copyright 2026 Sentry Navigation Contributors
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

#include <memory>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/observation.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "lqy_nav2_plugins/layers/lqy_intensity_voxel_layer.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/buffer.h"

// Supply a static map only on the first update, as an unchanged StaticLayer does.
class UnchangedStaticTestLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override { current_ = enabled_ = true; }
  void reset() override { first_update_ = true; }
  bool isClearable() override { return false; }
  void updateBounds(double, double, double, double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    if (first_update_) {
      *min_x = *min_y = -2.;
      *max_x = *max_y = 2.;
      first_update_ = false;
    }
  }
  void updateCosts(nav2_costmap_2d::Costmap2D & master,
    int min_i, int min_j, int max_i, int max_j) override
  {
    for (int y = min_j; y < max_j; ++y) {
      for (int x = min_i; x < max_i; ++x) {
        master.setCost(x, y, x == 140 ? nav2_costmap_2d::LETHAL_OBSTACLE :
          nav2_costmap_2d::FREE_SPACE);
      }
    }
  }

private:
  bool first_update_{true};
};

class IntensityVoxelLayerTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void initialize(bool rolling = false, bool static_and_inflation = false)
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({rclcpp::Parameter("track_unknown_space", static_and_inflation),
      rclcpp::Parameter("obstacles.origin_z", 0.0),
      rclcpp::Parameter("obstacles.observation_sources", ""),
      rclcpp::Parameter("inflation.inflation_radius", .42)});
    node_ = std::make_shared<nav2_util::LifecycleNode>("intensity_layer_test", "", options);
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
    map_ = std::make_unique<nav2_costmap_2d::LayeredCostmap>(
      "odom", rolling, static_and_inflation);
    map_->resizeMap(160, 160, .025, -2, -2);
    if (static_and_inflation) {
      auto static_layer = std::make_shared<UnchangedStaticTestLayer>();
      map_->addPlugin(static_layer);
      static_layer->initialize(map_.get(), "static", buffer_.get(), node_, group_);
    }
    obstacles_ = std::make_shared<lqy_nav2_costmap_2d::IntensityVoxelLayer>();
    map_->addPlugin(obstacles_);
    obstacles_->initialize(map_.get(), "obstacles", buffer_.get(), node_, group_);
    if (static_and_inflation) {
      auto inflation = std::make_shared<nav2_costmap_2d::InflationLayer>();
      map_->addPlugin(inflation);
      inflation->initialize(map_.get(), "inflation", buffer_.get(), node_, group_);
    }
    map_->setFootprint(nav2_costmap_2d::makeFootprintFromRadius(.32));
  }

  void observe(float x, float y, float elevation = .2F)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.frame_id = "odom";
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(
      4, "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(1);
    sensor_msgs::PointCloud2Iterator<float> px(cloud, "x"), py(cloud, "y"),
      pz(cloud, "z"), intensity(cloud, "intensity");
    *px = x;
    *py = y;
    *pz = .2F;
    *intensity = elevation;
    geometry_msgs::msg::Point origin;
    origin.z = .52;
    nav2_costmap_2d::Observation observation(origin, cloud, 10., .3, 10., .3);
    obstacles_->clearStaticObservations(true, false);
    obstacles_->addStaticObservation(observation, true, false);
  }

  unsigned char cost(double x, double y)
  {
    unsigned int mx, my;
    if (!map_->getCostmap()->worldToMap(x, y, mx, my)) {
      ADD_FAILURE() << "Point outside test map";
      return nav2_costmap_2d::NO_INFORMATION;
    }
    return map_->getCostmap()->getCost(mx, my);
  }

  nav2_util::LifecycleNode::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<nav2_costmap_2d::LayeredCostmap> map_;
  std::shared_ptr<lqy_nav2_costmap_2d::IntensityVoxelLayer> obstacles_;
};

TEST_F(IntensityVoxelLayerTest, DisappearingObservationClearsMaster)
{
  initialize();
  observe(.6F, 0.F);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(.6, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
  obstacles_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, MovingObservationDoesNotLeaveTrail)
{
  initialize();
  observe(.6F, 0.F);
  map_->updateMap(0, 0, 0);
  observe(-.8F, -.6F);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(-.8, -.6), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, DisablingLayerClearsPreviousObservations)
{
  initialize();
  observe(.6F, 0.F);
  map_->updateMap(0, 0, 0);
  ASSERT_TRUE(node_->set_parameter(rclcpp::Parameter("obstacles.enabled", false)).successful);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, RollingWindowClearsOldWorldPosition)
{
  initialize(true);
  observe(.6F, 0.F);
  map_->updateMap(0, 0, 0);
  obstacles_->clearStaticObservations(true, false);
  map_->updateMap(-.2, .1, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, CurrentObstaclesRemainMarkedAndGroundIsRejected)
{
  initialize();
  observe(.6F, 0.F);
  for (int i = 0; i < 3; ++i) {
    map_->updateMap(0, 0, 0);
    EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  observe(.6F, 0.F, .02F);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
}

TEST_F(IntensityVoxelLayerTest, RemovedObstacleClearsInflationWithStaticUnknownTrackingMap)
{
  initialize(false, true);
  observe(.6F, 0.F);
  map_->updateMap(0, 0, 0);
  ASSERT_EQ(cost(.6, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
  ASSERT_GT(cost(.6, .2), nav2_costmap_2d::FREE_SPACE);
  obstacles_->clearStaticObservations(true, false);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(.6, .2), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(1.51, 0), nav2_costmap_2d::LETHAL_OBSTACLE);
}

TEST_F(IntensityVoxelLayerTest, MovedObstacleRestoresFormerPassageWithStaticInflationLayers)
{
  initialize(false, true);
  observe(.6F, 0.F);
  map_->updateMap(0, 0, 0);
  observe(-.8F, -.6F);
  map_->updateMap(0, 0, 0);
  EXPECT_EQ(cost(.6, 0), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(.6, .2), nav2_costmap_2d::FREE_SPACE);
  EXPECT_EQ(cost(-.8, -.6), nav2_costmap_2d::LETHAL_OBSTACLE);
}
