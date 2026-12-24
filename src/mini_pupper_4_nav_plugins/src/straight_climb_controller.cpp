// SPDX-License-Identifier: Apache-2.0
#include "mini_pupper_4_nav_plugins/straight_climb_controller.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/exceptions.h"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mini_pupper_4_nav_plugins
{

namespace
{
constexpr double kWallsWithin = 3.0;      // m: walls further away don't count for their direction
}  // namespace

StraightClimbController::StraightClimbController()
: loader_("nav2_core", "nav2_core::Controller")
{
}

void StraightClimbController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("StraightClimbController: failed to lock the node");
  }
  logger_ = node->get_logger().get_child(name);
  clock_ = node->get_clock();
  tf_ = tf;
  base_frame_ = costmap_ros->getBaseFrameID();

  // the names are the primary controller's too (same plugin name), so ours start with climb_
  const auto parameter = [&](const std::string & key, auto value) {
      nav2_util::declare_parameter_if_not_declared(node, name + "." + key, rclcpp::ParameterValue(value));
      node->get_parameter(name + "." + key, value);
      return value;
    };
  StraightClimb::Parameters p;
  p.rise_on = parameter("climb_rise_on", p.rise_on);
  p.rise_off = parameter("climb_rise_off", p.rise_off);
  p.linear_vel = parameter("climb_linear_vel", p.linear_vel);
  p.lateral_vel = parameter("climb_lateral_vel", p.lateral_vel);
  p.angular_vel = parameter("climb_angular_vel", p.angular_vel);
  p.turn_angle = parameter("climb_turn_angle", p.turn_angle);
  p.turn_through = parameter("climb_turn_through", p.turn_through);
  p.gain = parameter("climb_gain", p.gain);
  p.max_steer = parameter("climb_max_steer", p.max_steer);
  p.realign = parameter("climb_realign", p.realign);
  p.line_offset = parameter("climb_line_offset", p.line_offset);
  p.wall_vel = parameter("climb_wall_vel", p.wall_vel);
  p.wall_clear = parameter("climb_wall_clear", p.wall_clear);
  p.wall_range = parameter("climb_wall_range", p.wall_range);
  p.wall_line = parameter("climb_wall_line", p.wall_line);
  p.wall_steer = parameter("climb_wall_steer", p.wall_steer);
  p.wall_aim = parameter("climb_wall_aim", p.wall_aim);
  wall_line_ = p.wall_line;
  walls_ = p.wall_vel > 0.0 || p.wall_line || p.wall_steer > 0.0;
  wall_range_ = p.wall_range;
  wall_reach_ = parameter("climb_wall_reach", wall_reach_);     // m ahead of and behind the body's centre that count as beside it
  p.max_time = parameter("climb_max_time", p.max_time);
  p.pass_time = parameter("climb_pass_time", p.pass_time);
  rule_ = StraightClimb(p);
  foot_frames_ = parameter(
    "climb_foot_frames", std::vector<std::string>{
      "front_left_leg_lower_link", "front_right_leg_lower_link", "back_left_leg_lower_link",
      "back_right_leg_lower_link"});
  foot_offset_ = parameter("climb_foot_offset", std::vector<double>{0.04225, 0.04225, 0.0});
  if (foot_frames_.size() != 4 || foot_offset_.size() != 3) {
    throw std::runtime_error(
            "StraightClimbController: climb_foot_frames takes 4 frames (front left, front right, back left, "
            "back right) and climb_foot_offset 3 numbers");
  }

  const auto primary = parameter(
    "climb_primary_controller",      // not "primary_controller": the rotation shim reads that one
    std::string("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"));
  primary_ = loader_.createSharedInstance(primary);       // throws, and the controller server says so, if there is none
  primary_->configure(parent, name, tf, costmap_ros);

  imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
    "imu/data", rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      const double t = rclcpp::Time(m->header.stamp).seconds();
      if (!headings_.empty() && t < headings_.back().first) {
        headings_.clear();
      }
      headings_.emplace_back(t, tf2::getYaw(m->orientation));
      while (headings_.front().first < t - 1.0) {
        headings_.pop_front();
      }
      imu_ = std::move(m);
    });
  if (walls_) {
    scan_sub_ = node->create_subscription<sensor_msgs::msg::LaserScan>(
      parameter("climb_scan_topic", std::string("scan")), rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        scan_ = std::move(m);
      });
  }
  monitor_sub_ = node->create_subscription<nav2_msgs::msg::CollisionMonitorState>(
    "collision_monitor_state", rclcpp::QoS(10),
    [this](nav2_msgs::msg::CollisionMonitorState::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool stop = m->action_type == nav2_msgs::msg::CollisionMonitorState::STOP;
      if (stop && !stopped_) {
        stopped_since_ = clock_->now();
      }
      stopped_ = stop;
    });
  state_pub_ = node->create_publisher<std_msgs::msg::Float32MultiArray>("straight_climb", rclcpp::QoS(10));
  RCLCPP_INFO(
    logger_, "StraightClimbController: up steps first straight up, then the path (%s)", primary.c_str());
}

void StraightClimbController::cleanup()
{
  primary_->cleanup();
  primary_.reset();
  imu_sub_.reset();
  scan_sub_.reset();
  monitor_sub_.reset();
  state_pub_.reset();
}

void StraightClimbController::activate()
{
  primary_->activate();
  state_pub_->on_activate();
}

void StraightClimbController::deactivate()
{
  primary_->deactivate();
  state_pub_->on_deactivate();
}

void StraightClimbController::setPlan(const nav_msgs::msg::Path & path)
{
  primary_->setPlan(path);        // comes with every replan, once a second: the climb goes on
}

bool StraightClimbController::cancel()
{
  return primary_->cancel();      // the primary controller runs in every pass, so it can slow down before a cancel
}

void StraightClimbController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  primary_->setSpeedLimit(speed_limit, percentage);
}

void StraightClimbController::reset()
{
  primary_->reset();
}

bool StraightClimbController::readFeet(StraightClimb::Input & in)
{
  sensor_msgs::msg::Imu::ConstSharedPtr imu;
  const rclcpp::Time now = clock_->now();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    imu = imu_;
    // the monitor reports changes only, so a stop from before a pause may be over
    if (stopped_ && (last_pass_.nanoseconds() == 0 || (now - last_pass_).seconds() > 1.0)) {
      stopped_since_ = now;
    }
    last_pass_ = now;
    in.stopped = stopped_ ? (now - stopped_since_).seconds() : 0.0;
  }
  const auto age = [&](const builtin_interfaces::msg::Time & stamp) {
      return (now - rclcpp::Time(stamp, clock_->get_clock_type())).seconds();
    };
  if (!imu || age(imu->header.stamp) > max_age_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "no recent imu/data: steps are not noticed");
    return false;
  }
  tf2::Quaternion q;
  tf2::fromMsg(imu->orientation, q);
  if (!(std::fabs(q.length2() - 1.0) < 0.1)) {        // also true for a NaN
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "imu/data has no orientation: steps are not noticed");
    return false;
  }
  const tf2::Vector3 up = tf2::Matrix3x3(q.normalized()).getRow(2);
  in.up = {up.x(), up.y(), up.z()};
  in.yaw = tf2::getYaw(q);
  const tf2::Vector3 offset(foot_offset_[0], foot_offset_[1], foot_offset_[2]);
  for (size_t i = 0; i < 4; ++i) {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_->lookupTransform(base_frame_, foot_frames_[i], tf2::TimePointZero);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "steps are not noticed: %s", e.what());
      return false;
    }
    if (age(t.header.stamp) > max_age_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 5000, "steps are not noticed: %s is %.1f s old", foot_frames_[i].c_str(),
        age(t.header.stamp));
      return false;
    }
    tf2::Transform leg;
    tf2::fromMsg(t.transform, leg);
    const tf2::Vector3 foot = leg * offset;
    in.feet[i] = {foot.x(), foot.y(), foot.z()};
  }
  return true;
}

void StraightClimbController::readWalls(StraightClimb::Input & in)
{
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = scan_;
  }
  if (!scan || (clock_->now() - rclcpp::Time(scan->header.stamp, clock_->get_clock_type())).seconds() > max_age_) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "no recent scan: side walls are not noticed");
    return;
  }
  tf2::Transform lidar;
  try {
    tf2::fromMsg(tf_->lookupTransform(base_frame_, scan->header.frame_id, tf2::TimePointZero).transform, lidar);
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "side walls are not noticed: %s", e.what());
    return;
  }
  // the points beside the body, in its own frame; the second nearest on each side, so that one stray point doesn't count
  std::array<std::array<double, 2>, 2> nearest;
  nearest.fill({std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()});
  std::vector<Point> points(scan->ranges.size(), {std::numeric_limits<double>::quiet_NaN(), 0.0});
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    const double r = scan->ranges[i], a = scan->angle_min + i * scan->angle_increment;
    if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
      continue;
    }
    const tf2::Vector3 p = lidar * tf2::Vector3(r * std::cos(a), r * std::sin(a), 0.0);
    if (r < kWallsWithin) {
      points[i] = {p.x(), p.y()};
    }
    const double d = std::fabs(p.y());
    if (std::fabs(p.x()) > wall_reach_ || d < 0.03 || d > wall_range_) {
      continue;
    }
    auto & n = nearest[p.y() > 0.0 ? 0 : 1];
    if (d < n[0]) {
      n[1] = n[0];
      n[0] = d;
    } else if (d < n[1]) {
      n[1] = d;
    }
  }
  in.left = nearest[0][1];
  in.right = nearest[1][1];
  const rclcpp::Time stamp(scan->header.stamp, clock_->get_clock_type());
  if (stamp == last_scan_) {
    return;                       // each scan counts once, with the heading at its time
  }
  last_scan_ = stamp;
  in.walls = wallDirection(points);
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto & h : headings_) {
    if (h.first > stamp.seconds() && std::isfinite(in.walls_yaw)) {
      break;
    }
    in.walls_yaw = h.second;
  }
}

geometry_msgs::msg::TwistStamped StraightClimbController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  auto out = primary_->computeVelocityCommands(pose, velocity, goal_checker);
  StraightClimb::Input in;
  if (!readFeet(in)) {
    return out;
  }
  if (walls_) {
    readWalls(in);
  }
  in.t = clock_->now().seconds();
  if (!wall_line_) {
    in.yaw = tf2::getYaw(pose.pose.orientation);      // else the IMU's own: the odometry's can jump when the computer is busy
  }
  in.command = {out.twist.linear.x, out.twist.linear.y, out.twist.angular.z};
  const bool was = rule_.climbing(), was_changed = rule_.changed();
  const Command c = rule_.step(in);
  if (rule_.climbing() != was || rule_.changed() != was_changed) {
    RCLCPP_INFO(
      logger_, "%s, commands %s (front feet %+.0f mm, line %+.0f deg)", rule_.climbing() ? "climbing" : "level",
      rule_.changed() ? "replaced" : "passed", 1000.0 * rule_.rise(), 180.0 / M_PI * rule_.offLine());
  }
  std_msgs::msg::Float32MultiArray state;
  state.data = {rule_.climbing() ? 1.0f : 0.0f, static_cast<float>(1000.0 * rule_.rise()),
    static_cast<float>(180.0 / M_PI * rule_.offLine()), rule_.changed() ? 1.0f : 0.0f,
    static_cast<float>(in.left), static_cast<float>(in.right), static_cast<float>(rule_.wallStep()),
    static_cast<float>(180.0 / M_PI * in.walls), static_cast<float>(180.0 / M_PI * rule_.aim()), rule_.wallLine() ? 1.0f : 0.0f};
  state_pub_->publish(state);
  out.twist.linear.x = c.vx;
  out.twist.linear.y = c.vy;
  out.twist.angular.z = c.wz;
  return out;
}

}  // namespace mini_pupper_4_nav_plugins

PLUGINLIB_EXPORT_CLASS(mini_pupper_4_nav_plugins::StraightClimbController, nav2_core::Controller)
