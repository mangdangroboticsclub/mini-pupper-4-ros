// SPDX-License-Identifier: Apache-2.0
#include "mini_pupper_4_nav_plugins/map_goal_checker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "angles/angles.h"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mini_pupper_4_nav_plugins
{

namespace
{
double distance(const geometry_msgs::msg::Pose & a, const geometry_msgs::msg::Pose & b)
{
  return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
}

bool changed(const geometry_msgs::msg::Transform & a, const geometry_msgs::msg::Transform & b)
{
  return std::hypot(a.translation.x - b.translation.x, a.translation.y - b.translation.y) > 1e-5 ||
         std::fabs(angles::shortest_angular_distance(tf2::getYaw(a.rotation), tf2::getYaw(b.rotation))) > 1e-5;
}
}  // namespace

void MapGoalChecker::initialize(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  const std::string & plugin_name,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>/*costmap_ros*/)
{
  plugin_name_ = plugin_name;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("MapGoalChecker: failed to lock the node");
  }
  logger_ = node->get_logger().get_child(plugin_name);
  clock_ = node->get_clock();
  std::string plan_topic;
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".xy_goal_tolerance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".yaw_goal_tolerance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".global_frame", rclcpp::ParameterValue(std::string("map")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".odom_frame", rclcpp::ParameterValue(std::string("odom")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".robot_base_frame", rclcpp::ParameterValue(std::string("base_link")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".plan_topic", rclcpp::ParameterValue(std::string("plan")));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".max_pose_age", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".confirm_timeout", rclcpp::ParameterValue(4.0));
  nav2_util::declare_parameter_if_not_declared(
    node, plugin_name + ".approach_xy_tolerance", rclcpp::ParameterValue(0.05));
  node->get_parameter(plugin_name + ".xy_goal_tolerance", xy_goal_tolerance_);
  node->get_parameter(plugin_name + ".yaw_goal_tolerance", yaw_goal_tolerance_);
  node->get_parameter(plugin_name + ".global_frame", global_frame_);
  node->get_parameter(plugin_name + ".odom_frame", odom_frame_);
  node->get_parameter(plugin_name + ".robot_base_frame", robot_base_frame_);
  node->get_parameter(plugin_name + ".plan_topic", plan_topic);
  node->get_parameter(plugin_name + ".max_pose_age", max_pose_age_);
  node->get_parameter(plugin_name + ".confirm_timeout", confirm_timeout_);
  node->get_parameter(plugin_name + ".approach_xy_tolerance", approach_xy_tolerance_);

  in_position_since_ = last_check_ = clock_->now();
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(clock_);
  // its own thread: the listener doesn't depend on the controller server's executor
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node, true);
  plan_sub_ = node->create_subscription<nav_msgs::msg::Path>(
    plan_topic, rclcpp::QoS(1),
    [this](const nav_msgs::msg::Path::ConstSharedPtr plan) {
      if (plan->poses.empty() || plan->header.frame_id != global_frame_) {
        return;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      goal_ = plan->poses.back();
      have_goal_ = true;
    });
  parameters_handle_ = node->add_on_set_parameters_callback(
    std::bind(&MapGoalChecker::onParameters, this, std::placeholders::_1));
  RCLCPP_INFO(
    logger_, "MapGoalChecker: arrival measured in %s -> %s and confirmed by a correction (or after %.1f s)",
    global_frame_.c_str(), robot_base_frame_.c_str(), confirm_timeout_);
}

void MapGoalChecker::reset()
{
  // called for every new plan, once a second: the confirmation is kept, and starts again in isGoalReached for a new goal
}

bool MapGoalChecker::isGoalReached(
  const geometry_msgs::msg::Pose & query_pose, const geometry_msgs::msg::Pose & goal_pose,
  const geometry_msgs::msg::Twist & /*velocity*/)
{
  geometry_msgs::msg::Pose goal;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_goal_) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "MapGoalChecker: no plan received; arrival not checked");
      return false;
    }
    goal = goal_.pose;
  }
  // The newest correction and the newest odometry, each on its own and without waiting. One map -> base_link lookup would
  // be up to half a second behind: SLAM Toolbox stamps map -> odom ahead of time (transform_timeout), and TF gives the
  // value for the odometry's stamp.
  geometry_msgs::msg::TransformStamped correction, odometry;
  try {
    correction = tf_buffer_->lookupTransform(global_frame_, odom_frame_, tf2::TimePointZero);
    odometry = tf_buffer_->lookupTransform(odom_frame_, robot_base_frame_, tf2::TimePointZero);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 5000, "MapGoalChecker: no %s -> %s -> %s transform (%s); arrival not checked",
      global_frame_.c_str(), odom_frame_.c_str(), robot_base_frame_.c_str(), e.what());
    in_position_ = confirmed_ = false;
    return false;
  }
  const rclcpp::Time now = clock_->now();
  for (const auto * t : {&correction, &odometry}) {
    // a static transform comes back stamped 0: it has no age
    const bool is_static = t->header.stamp.sec == 0 && t->header.stamp.nanosec == 0;
    const double age =
      is_static ? 0.0 : (now - rclcpp::Time(t->header.stamp, clock_->get_clock_type())).seconds();
    if (age > max_pose_age_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "MapGoalChecker: the %s -> %s transform is %.1f s old; arrival not checked",
        t->header.frame_id.c_str(), t->child_frame_id.c_str(), age);
      in_position_ = confirmed_ = false;
      return false;
    }
  }
  geometry_msgs::msg::Pose in_odom, pose;
  in_odom.position.x = odometry.transform.translation.x;
  in_odom.position.y = odometry.transform.translation.y;
  in_odom.position.z = odometry.transform.translation.z;
  in_odom.orientation = odometry.transform.rotation;
  tf2::doTransform(in_odom, pose, correction);

  // a new goal, or a pause in the checks, starts again; a new plan to the same goal does not
  const bool fresh = distance(goal, last_goal_) > 0.01 || (now - last_check_).seconds() > 0.5;
  if (fresh) {
    in_position_ = confirmed_ = false;
  }
  last_goal_ = goal;
  last_check_ = now;
  const bool corrected = !fresh && changed(correction.transform, last_correction_);
  last_correction_ = correction.transform;

  const double to_goal = distance(pose, goal);
  if (to_goal > xy_goal_tolerance_) {
    if (in_position_) {
      RCLCPP_INFO(
        logger_, "not there yet: a correction from SLAM puts the robot %.2f m from the goal", to_goal);
    } else if (distance(query_pose, goal_pose) <= xy_goal_tolerance_) {
      RCLCPP_INFO_THROTTLE(
        logger_, *clock_, 1000, "not there yet: %.2f m from the goal in %s, %.2f m by the odometry",
        to_goal, global_frame_.c_str(), distance(query_pose, goal_pose));
    }
    in_position_ = confirmed_ = false;
    return false;
  }
  if (!in_position_) {
    in_position_ = true;
    in_position_since_ = now;
  }
  if (corrected || (now - in_position_since_).seconds() >= confirm_timeout_) {
    confirmed_ = true;
  }
  return confirmed_ && std::fabs(
    angles::shortest_angular_distance(
      tf2::getYaw(pose.orientation), tf2::getYaw(goal.orientation))) <= yaw_goal_tolerance_;
}

bool MapGoalChecker::getTolerances(
  geometry_msgs::msg::Pose & pose_tolerance, geometry_msgs::msg::Twist & vel_tolerance)
{
  const double unused = std::numeric_limits<double>::lowest();
  pose_tolerance.position.x = pose_tolerance.position.y =
    confirmed_ ? xy_goal_tolerance_ : std::min(approach_xy_tolerance_, xy_goal_tolerance_);
  pose_tolerance.position.z = unused;
  pose_tolerance.orientation = nav2_util::geometry_utils::orientationAroundZAxis(yaw_goal_tolerance_);
  vel_tolerance.linear.x = vel_tolerance.linear.y = vel_tolerance.linear.z = unused;
  vel_tolerance.angular.x = vel_tolerance.angular.y = vel_tolerance.angular.z = unused;
  return true;
}

rcl_interfaces::msg::SetParametersResult MapGoalChecker::onParameters(
  const std::vector<rclcpp::Parameter> & parameters)
{
  for (const auto & p : parameters) {
    if (p.get_name() == plugin_name_ + ".xy_goal_tolerance") {
      xy_goal_tolerance_ = p.as_double();
    } else if (p.get_name() == plugin_name_ + ".yaw_goal_tolerance") {
      yaw_goal_tolerance_ = p.as_double();
    } else if (p.get_name() == plugin_name_ + ".confirm_timeout") {
      confirm_timeout_ = p.as_double();
    } else if (p.get_name() == plugin_name_ + ".approach_xy_tolerance") {
      approach_xy_tolerance_ = p.as_double();
    }
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

}  // namespace mini_pupper_4_nav_plugins

PLUGINLIB_EXPORT_CLASS(mini_pupper_4_nav_plugins::MapGoalChecker, nav2_core::GoalChecker)
