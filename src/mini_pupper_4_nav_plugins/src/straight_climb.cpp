// SPDX-License-Identifier: Apache-2.0
#include "mini_pupper_4_nav_plugins/straight_climb.hpp"

#include <algorithm>
#include <cmath>

namespace mini_pupper_4_nav_plugins
{

namespace
{
constexpr double kStill = 1e-3;
constexpr double kClearTilt = 7.0 * M_PI / 180.0;      // rad: under it gravity doesn't show the uphill direction
constexpr double kAligned = 0.05;         // rad
constexpr double kWallDeadBand = 0.01;    // m

double wrap(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

double height(const Vec3 & foot, const Vec3 & up)
{
  return foot.x * up.x + foot.y * up.y + foot.z * up.z;
}
}  // namespace

Command StraightClimb::step(const Input & in)
{
  const Command & cmd = in.command;
  changed_ = false;
  const bool still = std::max({std::fabs(cmd.vx), std::fabs(cmd.vy), std::fabs(cmd.wz)}) < kStill;
  if (still || cmd.vx < -kStill) {
    // a stop or backing up; and a standing robot may hold a foot up, so its feet say nothing about the ground
    walking_ = false;
    return cmd;
  }
  if (in.t - last_t_ > p_.forget_time || in.t < last_t_) {
    samples_.clear();
    climbing_ = false;
    pass_until_ = -1e18;
  }
  const double dt = walking_ ? std::clamp(in.t - last_t_, 0.0, 0.5) : 0.0;
  walking_ = true;
  last_t_ = in.t;

  const double c = std::cos(in.yaw), s = std::sin(in.yaw);
  samples_.push_back(
    {in.t,
      std::min(height(in.feet[0], in.up), height(in.feet[1], in.up)) -
      std::min(height(in.feet[2], in.up), height(in.feet[3], in.up)),
      c * in.up.x - s * in.up.y, s * in.up.x + c * in.up.y});
  while (samples_.front().t < in.t - p_.window) {
    samples_.pop_front();
  }
  if (in.t - samples_.front().t >= 0.6 * p_.window) {       // less just after a stop: nothing changes yet
    double rise = 0.0, x = 0.0, y = 0.0;
    for (const auto & v : samples_) {
      rise += v.rise;
      x += v.up_x;
      y += v.up_y;
    }
    const double n = static_cast<double>(samples_.size());
    rise_ = rise / n;
    const double tilt = std::asin(std::min(1.0, std::hypot(x, y) / n)), uphill = std::atan2(y, x);
    if (!climbing_) {
      if (rise_ > p_.rise_on) {
        climbing_ = true;
        low_ = realign_ = false;
        held_ = 0.0;
        line_ = uphill;
      }
    } else if (rise_ < p_.rise_off) {
      if (!low_) {
        low_ = true;
        low_since_ = in.t;
      }
      climbing_ = in.t - low_since_ < p_.off_time;
    } else {
      low_ = false;
      if (tilt > kClearTilt && rise_ > p_.rise_on) {
        // the average over the climb: a robot that gets twisted later feels "uphill" where its nose points
        line_ = wrap(line_ + wrap(uphill - line_) * std::min(1.0, dt / std::max(p_.line_time, held_)));
      }
    }
  }
  if (!climbing_) {
    return cmd;
  }
  off_line_ = wrap(line_ + p_.line_offset - in.yaw);
  held_ += dt;
  // stopped by the collision monitor while pointing off the line: back to the line, all the way, although the turn itself
  // ends the stop
  const bool stopped = in.stopped > p_.stopped_time, aligned = !p_.realign || std::fabs(off_line_) < kAligned;
  realign_ = !aligned && (realign_ || stopped);
  if (held_ > p_.max_time || (stopped && aligned)) {
    held_ = 0.0;                  // the robot is held, and not for being off the line: Nav2's turn
    pass_until_ = in.t + p_.pass_time;
  }
  if (in.t < pass_until_) {
    return cmd;
  }
  changed_ = true;
  wall_step_ = 0.0;
  if (realign_ || std::fabs(off_line_) > p_.turn_angle) {
    return {0.0, 0.0, std::copysign(p_.angular_vel, off_line_)};
  }
  // along the line, also when the robot points a little off it: walking where it points, it would drift into a wall
  const double v = std::max(cmd.vx, p_.linear_vel);
  if (p_.wall_vel > 0.0) {
    // the place between the walls: a foot beside a wall catches on the steps' edges there
    const bool l = in.left < p_.wall_range, r = in.right < p_.wall_range;
    double off = 0.0;             // m to go to the left
    if (l && r) {
      off = 0.5 * (in.left - in.right);
    } else if (l) {
      off = std::min(0.0, in.left - p_.wall_clear);
    } else if (r) {
      off = std::max(0.0, p_.wall_clear - in.right);
    }
    if (std::fabs(off) > kWallDeadBand) {
      wall_step_ = std::clamp(p_.wall_gain * off, -p_.wall_vel, p_.wall_vel);
    }
  }
  const double side = std::max(p_.lateral_vel, p_.wall_vel);
  return {v,
    std::clamp(std::clamp(v * std::tan(off_line_), -p_.lateral_vel, p_.lateral_vel) + wall_step_, -side, side),
    std::clamp(p_.gain * off_line_, -p_.max_steer, p_.max_steer)};
}

}  // namespace mini_pupper_4_nav_plugins
