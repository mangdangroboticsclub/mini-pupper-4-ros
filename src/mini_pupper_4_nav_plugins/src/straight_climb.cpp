// SPDX-License-Identifier: Apache-2.0
#include "mini_pupper_4_nav_plugins/straight_climb.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace mini_pupper_4_nav_plugins
{

namespace
{
constexpr double kStill = 1e-3;
constexpr double kClearTilt = 7.0 * M_PI / 180.0;      // rad: under it gravity doesn't show the uphill direction
constexpr double kAligned = 0.05;         // rad
constexpr double kWallDeadBand = 0.01;    // m
constexpr double kQuarter = 0.5 * M_PI;
constexpr double kWallsLost = 10.0;       // s without a wall in sight, after which gravity's line counts again
constexpr double kStraight = 4.0;         // s without the offset after the collision monitor stopped the robot
constexpr double kLongestTurn = 5.0;      // s of a turn carried through, after which it walks on for kWalkOn
constexpr double kWalkOn = 1.0;           // s
constexpr double kWrongWall = 1.0;        // rad from gravity's average, above which the line isn't along the right walls
constexpr double kChord = 0.09;           // m between two points of a wall whose direction is read
constexpr double kLongestChord = 0.25;    // m
constexpr double kMinWall = 0.15;         // m of wall in sight
constexpr double kMinAgree = 0.3;         // 1: all walls are parallel or square to each other; 0: any direction

double wrap(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

// the angle within an eighth of a turn, for a direction that repeats every quarter turn
double wrapQuarter(double a)
{
  return std::remainder(a, kQuarter);
}

double height(const Vec3 & foot, const Vec3 & up)
{
  return foot.x * up.x + foot.y * up.y + foot.z * up.z;
}
}  // namespace

double wallDirection(const std::vector<Point> & scan)
{
  struct Chord
  {
    double angle, length;
  };
  const size_t n = scan.size();
  std::vector<Chord> chords;
  double all = 0.0, c = 0.0, s = 0.0;
  for (size_t i = 0; i < n; ++i) {
    // to the first point kChord away: beside a wall that's many beams, far from it a few
    const Point & a = scan[i];
    size_t k = 2;
    double dx = 0.0, dy = 0.0, length = 0.0;
    for (; k <= n / 10; ++k) {
      dx = scan[(i + k) % n].x - a.x;
      dy = scan[(i + k) % n].y - a.y;
      length = std::hypot(dx, dy);
      if (length >= kChord) {         // a NaN doesn't
        break;
      }
    }
    if (k > n / 10 || length > kLongestChord) {
      continue;
    }
    // not over a gap, and not across a corner: the point in the middle of the beams lies on the chord, away from its ends
    const Point & m = scan[(i + k / 2) % n], & next = scan[(i + 1) % n];
    const double to_m = std::hypot(m.x - a.x, m.y - a.y) / length;
    if (!(std::fabs(dx * (m.y - a.y) - dy * (m.x - a.x)) < 0.008 * length && to_m > 0.15 && to_m < 0.85)) {
      continue;
    }
    // each chord counts with the wall up to the next beam, so that a wall counts by its length and not by its beams
    const double weight = std::hypot(next.x - a.x, next.y - a.y);
    if (!(weight < 0.1)) {
      continue;
    }
    chords.push_back({std::atan2(dy, dx), weight});
    all += weight;
    c += weight * std::cos(4.0 * chords.back().angle);
    s += weight * std::sin(4.0 * chords.back().angle);
  }
  if (all < kMinWall || std::hypot(c, s) < kMinAgree * all) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  double angle = std::atan2(s, c) / 4.0;
  for (const double near : {0.21, 0.105}) {       // again, with only the chords close to the result
    c = s = 0.0;
    for (const auto & chord : chords) {
      if (std::fabs(wrapQuarter(chord.angle - angle)) < near) {
        c += chord.length * std::cos(4.0 * chord.angle);
        s += chord.length * std::sin(4.0 * chord.angle);
      }
    }
    if (std::hypot(c, s) < 1e-9) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    angle = std::atan2(s, c) / 4.0;
  }
  return angle;
}

void StraightClimb::readWallLine(const Input & in)
{
  if (!std::isfinite(in.walls)) {
    return;
  }
  const double a = 4.0 * ((std::isfinite(in.walls_yaw) ? in.walls_yaw : in.yaw) + in.walls), since = in.t - walls_t_;
  const double k = since > kWallsLost || since < 0.0 ? 1.0 : std::min(1.0, std::min(since, 0.3) / p_.wall_line_time);
  walls_c_ += k * (std::cos(a) - walls_c_);
  walls_s_ += k * (std::sin(a) - walls_s_);
  walls_t_ = in.t;
}

double StraightClimb::place(const Input & in) const
{
  const bool l = in.left < p_.wall_range, r = in.right < p_.wall_range;
  double off = 0.0;
  if (l && r) {
    off = 0.5 * (in.left - in.right);
  } else if (l) {
    off = std::min(0.0, in.left - p_.wall_clear);
  } else if (r) {
    off = std::max(0.0, p_.wall_clear - in.right);
  }
  return std::fabs(off) > kWallDeadBand ? off : 0.0;
}

Command StraightClimb::step(const Input & in)
{
  const Command & cmd = in.command;
  changed_ = false;
  readWallLine(in);
  const bool still = std::max({std::fabs(cmd.vx), std::fabs(cmd.vy), std::fabs(cmd.wz)}) < kStill;
  if (still || cmd.vx < -kStill) {
    // a stop or backing up; and a standing robot may hold a foot up, so its feet say nothing about the ground
    walking_ = false;
    return cmd;
  }
  if (in.t - last_t_ > p_.forget_time || in.t < last_t_) {
    samples_.clear();
    climbing_ = false;
    pass_until_ = straight_until_ = no_turn_until_ = -1e18;
    turn_since_ = -1.0;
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
        low_ = realign_ = on_walls_ = false;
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
  double line = line_;
  if (p_.wall_line && in.t - walls_t_ < kWallsLost) {
    // the walls' direction nearest to gravity's line at first, later to the walls' own line
    const double from = on_walls_ && std::fabs(wrap(walls_line_ - line)) < kWrongWall ? walls_line_ : line;
    line = walls_line_ = wrap(from + wrapQuarter(std::atan2(walls_s_, walls_c_) / 4.0 - from));
    on_walls_ = true;
  } else {
    on_walls_ = false;
  }
  const bool stopped = in.stopped > p_.stopped_time;
  if (stopped) {
    straight_until_ = in.t + kStraight;           // the offset may be what points it at the wall
  }
  off_line_ = wrap(line + (on_walls_ && in.t < straight_until_ ? 0.0 : p_.line_offset) - in.yaw);
  held_ += dt;
  // stopped by the collision monitor while pointing off the line: back to the line, all the way, although the turn itself
  // ends the stop
  const bool aligned = !p_.realign || std::fabs(off_line_) < kAligned;
  const bool far = p_.turn_through && std::fabs(off_line_) > p_.turn_angle && in.t >= no_turn_until_;
  realign_ = far || (std::fabs(off_line_) >= kAligned && (p_.realign || p_.turn_through) && (realign_ || (stopped && !aligned)));
  if (held_ > p_.max_time || (stopped && aligned)) {
    held_ = 0.0;                  // the robot is held, and not for being off the line: Nav2's turn
    pass_until_ = in.t + p_.pass_time;
  }
  if (in.t < pass_until_) {
    return cmd;
  }
  changed_ = true;
  wall_step_ = 0.0;
  // the place between the walls: a foot beside a wall catches on the steps' edges there
  const double off = place(in);
  aim_ = std::clamp(p_.wall_steer * off, -p_.wall_aim, p_.wall_aim);
  const bool turn_now = realign_ || (std::fabs(off_line_) > p_.turn_angle && in.t >= no_turn_until_);
  if (!turn_now) {
    turn_since_ = -1.0;
  } else if (turn_since_ < 0.0) {
    turn_since_ = in.t;
  } else if (p_.turn_through && in.t - turn_since_ > kLongestTurn) {
    no_turn_until_ = in.t + kWalkOn;              // it doesn't get there: something holds it
    turn_since_ = -1.0;
    realign_ = false;
  }
  if (turn_now && in.t >= no_turn_until_) {
    return {0.0, 0.0, std::copysign(p_.angular_vel, off_line_)};
  }
  const double turn = off_line_ + aim_;           // the aim only steers: a robot that stops to turn doesn't climb
  // along the line, also when the robot points a little off it: walking where it points, it would drift into a wall
  const double v = std::max(cmd.vx, p_.linear_vel);
  if (p_.wall_vel > 0.0) {
    wall_step_ = std::clamp(p_.wall_gain * off, -p_.wall_vel, p_.wall_vel);
  }
  const double side = std::max(p_.lateral_vel, p_.wall_vel);
  return {v,
    std::clamp(std::clamp(v * std::tan(turn), -p_.lateral_vel, p_.lateral_vel) + wall_step_, -side, side),
    std::clamp(p_.gain * turn, -p_.max_steer, p_.max_steer)};
}

}  // namespace mini_pupper_4_nav_plugins
