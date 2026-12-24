// SPDX-License-Identifier: Apache-2.0
#ifndef MINI_PUPPER_4_NAV_PLUGINS__MAP_GOAL_CHECKER_HPP_
#define MINI_PUPPER_4_NAV_PLUGINS__MAP_GOAL_CHECKER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace mini_pupper_4_nav_plugins
{

// Like Nav2's SimpleGoalChecker (same parameters: xy_goal_tolerance, yaw_goal_tolerance), but on the robot's newest pose in
// global_frame (default "map") against the end of the newest plan, and the position must be confirmed by SLAM.
// - The controller server compares both in "odom" and converts the goal with the map -> odom transform at the plan's time
//   stamp, so a correction from SLAM is not seen until the next plan.
// - A legged robot held by an obstacle keeps "walking" in its odometry. Between two corrections the map pose follows the
//   odometry, so it arrives too. The position counts only once a correction has come in while the robot was within
//   xy_goal_tolerance and has left it there, or when none has come for confirm_timeout (s, default 4.0).
// Until then the controller is given approach_xy_tolerance (m, default 0.05), so that the robot walks on toward the goal
// (SLAM only corrects a robot that moves); afterwards xy_goal_tolerance, so that it turns to the goal's heading.
// Without a plan, a transform or a transform younger than max_pose_age (s, default 2.0) the goal is not reached, and the
// log says so, at most every 5 s.
// Extra parameters: global_frame, odom_frame, robot_base_frame, plan_topic, max_pose_age, confirm_timeout,
// approach_xy_tolerance.
// It doesn't derive from SimpleGoalChecker: linking that plugin's library here would keep Nav2 from loading it by name.
class MapGoalChecker : public nav2_core::GoalChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void reset() override;
  bool isGoalReached(
    const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
    const geometry_msgs::msg::Twist & velocity) override;
  bool getTolerances(
    geometry_msgs::msg::Pose & pose_tolerance, geometry_msgs::msg::Twist & vel_tolerance) override;

private:
  rcl_interfaces::msg::SetParametersResult onParameters(const std::vector<rclcpp::Parameter> & parameters);

  std::string plugin_name_;
  double xy_goal_tolerance_{0.25};
  double yaw_goal_tolerance_{0.25};
  double approach_xy_tolerance_{0.05};
  double confirm_timeout_{4.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_handle_;
  std::string global_frame_;
  std::string odom_frame_;
  std::string robot_base_frame_;
  double max_pose_age_{2.0};
  rclcpp::Logger logger_{rclcpp::get_logger("MapGoalChecker")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  std::mutex mutex_;
  bool have_goal_{false};
  geometry_msgs::msg::PoseStamped goal_;   // the newest plan's end; guarded by mutex_
  bool in_position_{false};
  bool confirmed_{false};
  rclcpp::Time in_position_since_;
  rclcpp::Time last_check_;
  geometry_msgs::msg::Pose last_goal_;
  geometry_msgs::msg::Transform last_correction_;
};

}  // namespace mini_pupper_4_nav_plugins

#endif  // MINI_PUPPER_4_NAV_PLUGINS__MAP_GOAL_CHECKER_HPP_
