// SPDX-License-Identifier: Apache-2.0
#ifndef MINI_PUPPER_4_NAV_PLUGINS__STRAIGHT_CLIMB_CONTROLLER_HPP_
#define MINI_PUPPER_4_NAV_PLUGINS__STRAIGHT_CLIMB_CONTROLLER_HPP_

#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "mini_pupper_4_nav_plugins/straight_climb.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_msgs/msg/collision_monitor_state.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

namespace mini_pupper_4_nav_plugins
{

// A Nav2 controller around another one (`climb_primary_controller`), as Nav2's rotation shim is. The primary controller follows
// the path; while the robot climbs a step or stairs, StraightClimb replaces its command. The feet come from TF (the joint
// angles), the attitude from the IMU: the pose a controller is given is flat.
class StraightClimbController : public nav2_core::Controller
{
public:
  StraightClimbController();

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;
  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;
  bool cancel() override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  bool readFeet(StraightClimb::Input & in);
  void readWalls(StraightClimb::Input & in);

  // the loader outlives the controller it made
  pluginlib::ClassLoader<nav2_core::Controller> loader_;
  nav2_core::Controller::Ptr primary_;
  StraightClimb rule_;

  rclcpp::Logger logger_{rclcpp::get_logger("StraightClimbController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string base_frame_;
  std::vector<std::string> foot_frames_;
  std::vector<double> foot_offset_;
  double max_age_{0.5};
  bool walls_{false}, wall_line_{false};
  double wall_reach_{0.12}, wall_range_{0.30};

  std::mutex mutex_;                              // the subscriptions run in the node's own thread
  sensor_msgs::msg::Imu::ConstSharedPtr imu_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  std::deque<std::pair<double, double>> headings_;     // the last second of the IMU's: stamp (s), heading (rad)
  rclcpp::Time last_scan_{0, 0, RCL_ROS_TIME};
  bool stopped_{false};
  rclcpp::Time stopped_since_, last_pass_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav2_msgs::msg::CollisionMonitorState>::SharedPtr monitor_sub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float32MultiArray>::SharedPtr state_pub_;
};

}  // namespace mini_pupper_4_nav_plugins

#endif  // MINI_PUPPER_4_NAV_PLUGINS__STRAIGHT_CLIMB_CONTROLLER_HPP_
