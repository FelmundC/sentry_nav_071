// Copyright 2024 Polaris Xia
// Copyright 2025 Lihan Chen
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

#include "lqy_nav2_plugins/behaviors/lqy_back_up_free_space.hpp"

#include <cmath>

namespace lqy_nav2_behaviors
{

void BackUpFreeSpace::onConfigure()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  nav2_util::declare_parameter_if_not_declared(node, "max_radius", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(node, "free_threshold", rclcpp::ParameterValue(5));
  nav2_util::declare_parameter_if_not_declared(node, "free_cost_threshold", rclcpp::ParameterValue(0));
  nav2_util::declare_parameter_if_not_declared(
    node, "service_name", rclcpp::ParameterValue("local_costmap/get_costmap"));
  nav2_util::declare_parameter_if_not_declared(node, "visualize", rclcpp::ParameterValue(false));

  node->get_parameter("max_radius", max_radius_);
  node->get_parameter("free_threshold", free_threshold_);
  node->get_parameter("free_cost_threshold", free_cost_threshold_);
  node->get_parameter("service_name", service_name_);
  node->get_parameter("visualize", visualize_);

  costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(service_name_);

  if (visualize_) {
    marker_pub_ = node->template create_publisher<visualization_msgs::msg::MarkerArray>(
      "back_up_free_space_markers", 1);
    marker_pub_->on_activate();
  }
}

void BackUpFreeSpace::onCleanup()
{
  costmap_client_.reset();
  marker_pub_.reset();
}

nav2_behaviors::Status BackUpFreeSpace::onRun(
  const std::shared_ptr<const BackUpAction::Goal> command)
{
  if (!costmap_client_->wait_for_service(std::chrono::seconds(1))) {
    RCLCPP_WARN(logger_, "BackUpFreeSpace: service %s unavailable after 1 s", service_name_.c_str());
    return nav2_behaviors::Status::FAILED;
  }

  auto request = std::make_shared<nav2_msgs::srv::GetCostmap::Request>();
  auto result = costmap_client_->async_send_request(request);
  if (result.wait_for(std::chrono::seconds(1)) == std::future_status::timeout) {
    costmap_client_->remove_pending_request(result.request_id);
    RCLCPP_ERROR(logger_, "BackUpFreeSpace: %s did not respond within 1 s", service_name_.c_str());
    return nav2_behaviors::Status::FAILED;
  }

  const auto response = result.get();
  const auto & costmap = response->map;
  if (costmap.data.empty() || costmap.metadata.resolution <= 0.) {
    RCLCPP_ERROR(logger_, "BackUpFreeSpace: %s returned an invalid map", service_name_.c_str());
    return nav2_behaviors::Status::FAILED;
  }
  global_frame_ = costmap.header.frame_id;

  if (!nav2_util::getCurrentPose(
        initial_pose_, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
    return nav2_behaviors::Status::FAILED;
  }

  geometry_msgs::msg::Pose2D pose;
  pose.x = initial_pose_.pose.position.x;
  pose.y = initial_pose_.pose.position.y;
  pose.theta = tf2::getYaw(initial_pose_.pose.orientation);

  // Find the best direction to back up
  float best_angle = 0.0F;
  auto free_points = gatherFreePoints(
    costmap, pose, static_cast<float>(max_radius_), static_cast<unsigned char>(free_cost_threshold_));

  if (!free_points.empty() && static_cast<int>(free_points.size()) >= free_threshold_) {
    double avg_x = 0.0;
    double avg_y = 0.0;
    for (const auto & p : free_points) {
      avg_x += p.x;
      avg_y += p.y;
    }
    avg_x /= free_points.size();
    avg_y /= free_points.size();
    best_angle = std::atan2(avg_y - pose.y, avg_x - pose.x);
    RCLCPP_INFO(
      logger_,
      "BackUpFreeSpace selected centroid direction (free_points=%zu, free_cost_threshold=%d)",
      free_points.size(), free_cost_threshold_);
  } else {
    // Fallback to sector search when free area is sparse.
    const auto direction = findBestDirection(costmap, pose, max_radius_);
    if (!direction) {
      RCLCPP_WARN(logger_, "BackUpFreeSpace: no open sector within %.2f m", max_radius_);
      return nav2_behaviors::Status::FAILED;
    }
    best_angle = *direction;
    RCLCPP_INFO(
      logger_,
      "BackUpFreeSpace fallback to sector direction (free_points=%zu < free_threshold=%d)",
      free_points.size(), free_threshold_);
  }

  // The search uses costmap axes, while cmd_vel uses robot_base_frame.
  twist_x_ = std::cos(best_angle - pose.theta) * std::abs(command->speed);
  twist_y_ = std::sin(best_angle - pose.theta) * std::abs(command->speed);
  command_x_ = command->target.x;
  command_time_allowance_ = command->time_allowance;

  end_time_ = clock_->now() + command_time_allowance_;

  RCLCPP_INFO(
    logger_, "BackUpFreeSpace: requested %.3f m at %.3f rad", std::fabs(command_x_), best_angle);

  return nav2_behaviors::Status::SUCCEEDED;
}

nav2_behaviors::Status BackUpFreeSpace::onCycleUpdate()
{
  rclcpp::Duration time_remaining = end_time_ - clock_->now();
  if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0) {
    stopRobot();
    RCLCPP_WARN(
      logger_,
      "BackUpFreeSpace exceeded the %.2f s allowance", command_time_allowance_.seconds());
    return nav2_behaviors::Status::FAILED;
  }

  geometry_msgs::msg::PoseStamped current_pose;
  if (!nav2_util::getCurrentPose(
        current_pose, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    stopRobot();
    RCLCPP_ERROR(logger_, "BackUpFreeSpace: lost current robot pose");
    return nav2_behaviors::Status::FAILED;
  }

  float diff_x = initial_pose_.pose.position.x - current_pose.pose.position.x;
  float diff_y = initial_pose_.pose.position.y - current_pose.pose.position.y;
  float distance = hypot(diff_x, diff_y);

  feedback_->distance_traveled = distance;
  action_server_->publish_feedback(feedback_);

  if (distance >= std::fabs(command_x_)) {
    stopRobot();
    return nav2_behaviors::Status::SUCCEEDED;
  }

  auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
  cmd_vel->linear.y = twist_y_;
  cmd_vel->linear.x = twist_x_;

  geometry_msgs::msg::Pose2D pose;
  pose.x = current_pose.pose.position.x;
  pose.y = current_pose.pose.position.y;
  pose.theta = tf2::getYaw(current_pose.pose.orientation);

  if (!isCollisionFree(distance, cmd_vel.get(), pose)) {
    stopRobot();
    RCLCPP_WARN(logger_, "BackUpFreeSpace: predicted collision along the selected direction");
    return nav2_behaviors::Status::FAILED;
  }

  vel_pub_->publish(std::move(cmd_vel));

  return nav2_behaviors::Status::RUNNING;
}

std::optional<float> BackUpFreeSpace::findBestDirection(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius)
{
  constexpr int count = 64;
  constexpr float step = 2.0 * M_PI / count;
  const auto & map = costmap.metadata;
  const auto & origin = map.origin.position;
  bool clear[count];
  for (int k = 0; k < count; ++k) {
    const float angle = k * step;
    clear[k] = true;
    for (float r = 0; r <= radius; r += map.resolution) {
      const int x = std::floor((pose.x + r * std::cos(angle) - origin.x) / map.resolution);
      const int y = std::floor((pose.y + r * std::sin(angle) - origin.y) / map.resolution);
      if (x < 0 || y < 0 || x >= static_cast<int>(map.size_x) ||
        y >= static_cast<int>(map.size_y) || costmap.data[y * map.size_x + x] >= 253)
      {
        clear[k] = false;
        break;
      }
    }
  }

  // Include sectors spanning the first and last direction in the sweep.
  int run = 0, longest = 0, last = 0;
  for (int k = 0; k < 2 * count && longest < count; ++k) {
    run = clear[k % count] ? run + 1 : 0;
    if (run > longest) {
      longest = run;
      last = k;
    }
  }
  if (!longest) {return std::nullopt;}
  if (visualize_) {
    visualize(pose, radius, (last - longest + 1) * step, last * step);
  }
  return (last - (longest - 1) / 2) * step;
}

std::vector<geometry_msgs::msg::Point> BackUpFreeSpace::gatherFreePoints(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius,
  unsigned char free_cost_threshold)
{
  std::vector<geometry_msgs::msg::Point> results;
  for (unsigned int i = 0; i < costmap.metadata.size_x; i++) {
    for (unsigned int j = 0; j < costmap.metadata.size_y; j++) {
      auto idx = i + j * costmap.metadata.size_x;
      auto x = (i + 0.5) * costmap.metadata.resolution + costmap.metadata.origin.position.x;
      auto y = (j + 0.5) * costmap.metadata.resolution + costmap.metadata.origin.position.y;
      if (
        std::hypot(x - pose.x, y - pose.y) <= radius &&
        costmap.data[idx] <= free_cost_threshold)
      {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        results.push_back(p);
      }
    }
  }
  return results;
}

void BackUpFreeSpace::visualize(
  geometry_msgs::msg::Pose2D pose, float radius, float first_safe_angle, float last_unsafe_angle)
{
  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker sector_marker;
  sector_marker.header.frame_id = global_frame_;
  sector_marker.header.stamp = clock_->now();
  sector_marker.ns = "direction";
  sector_marker.id = 0;
  sector_marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  sector_marker.action = visualization_msgs::msg::Marker::ADD;
  sector_marker.scale.x = 1.0;
  sector_marker.scale.y = 1.0;
  sector_marker.scale.z = 1.0;
  sector_marker.color.r = 0.0f;
  sector_marker.color.g = 1.0f;
  sector_marker.color.b = 0.0f;
  sector_marker.color.a = 0.2f;

  const float angle_step = 0.05f;
  for (float angle = first_safe_angle; angle <= last_unsafe_angle; angle += angle_step) {
    const float next_angle = std::min(angle + angle_step, last_unsafe_angle);

    geometry_msgs::msg::Point origin;
    origin.x = pose.x;
    origin.y = pose.y;
    origin.z = 0.0;

    geometry_msgs::msg::Point p1;
    p1.x = pose.x + radius * std::cos(angle);
    p1.y = pose.y + radius * std::sin(angle);
    p1.z = 0.0;

    geometry_msgs::msg::Point p2;
    p2.x = pose.x + radius * std::cos(next_angle);
    p2.y = pose.y + radius * std::sin(next_angle);
    p2.z = 0.0;

    sector_marker.points.push_back(origin);
    sector_marker.points.push_back(p1);
    sector_marker.points.push_back(p2);
  }
  markers.markers.push_back(sector_marker);

  auto create_arrow = [&](float angle, int id, float r, float g, float b) {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = global_frame_;
    arrow.header.stamp = clock_->now();
    arrow.ns = "direction";
    arrow.id = id;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.05;
    arrow.scale.y = 0.1;
    arrow.scale.z = 0.1;
    arrow.color.r = r;
    arrow.color.g = g;
    arrow.color.b = b;
    arrow.color.a = 1.0;

    geometry_msgs::msg::Point start;
    start.x = pose.x;
    start.y = pose.y;
    start.z = 0.0;

    geometry_msgs::msg::Point end;
    end.x = start.x + radius * std::cos(angle);
    end.y = start.y + radius * std::sin(angle);
    end.z = 0.0;

    arrow.points.push_back(start);
    arrow.points.push_back(end);
    return arrow;
  };

  markers.markers.push_back(create_arrow(first_safe_angle, 1, 0.0f, 0.0f, 1.0f));
  markers.markers.push_back(create_arrow(last_unsafe_angle, 2, 0.0f, 0.0f, 1.0f));

  const float best_angle = (first_safe_angle + last_unsafe_angle) / 2.0f;
  markers.markers.push_back(create_arrow(best_angle, 3, 0.0f, 1.0f, 0.0f));

  marker_pub_->publish(markers);
}

}  // namespace lqy_nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(lqy_nav2_behaviors::BackUpFreeSpace, nav2_core::Behavior)
