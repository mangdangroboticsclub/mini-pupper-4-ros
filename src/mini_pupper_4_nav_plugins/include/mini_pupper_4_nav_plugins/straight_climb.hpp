// SPDX-License-Identifier: Apache-2.0
#ifndef MINI_PUPPER_4_NAV_PLUGINS__STRAIGHT_CLIMB_HPP_
#define MINI_PUPPER_4_NAV_PLUGINS__STRAIGHT_CLIMB_HPP_

#include <array>
#include <deque>
#include <limits>
#include <vector>

namespace mini_pupper_4_nav_plugins
{

struct Vec3
{
  double x{0.0}, y{0.0}, z{0.0};
};

struct Command
{
  double vx{0.0}, vy{0.0}, wz{0.0};
};

struct Point
{
  double x{0.0}, y{0.0};
};

// The direction of the walls around the robot, modulo a quarter turn (rad, within an eighth of a turn of the nose), from
// the points of one level scan in the order of its beams; a beam without a hit is a NaN. NaN if there's too little wall
// or the walls don't agree.
double wallDirection(const std::vector<Point> & scan);

// Up a step or stairs: first straight up, then the path's curve. The rule alone, without ROS (StraightClimbController
// feeds it).
//
// While the front feet stand higher than the hind feet, a walking or turning command is replaced by what a goal straight
// up the stairs would get: forward along the uphill line, or a turn on the spot back to it when the robot is far off.
// When the hind feet are up too, commands pass again.
//
// The rise is the height of the lower front foot over the lower hind foot, seen level, averaged over `window`. A walking
// robot always has a foot of each pair on the ground, so this is the ground's rise under the feet, whatever the body does:
// about 0 on a flat floor, and the height of the last step until the hind feet have climbed it. A slope across the robot
// doesn't count.
//
// Uphill is felt from gravity. That's a rough direction, because a walking body leans; with `wall_line` the line is the
// direction of the walls around the robot that lies nearest to it.
class StraightClimb
{
public:
  struct Parameters
  {
    double rise_on{0.008};        // m
    double rise_off{0.005};       // m, for off_time
    double off_time{0.3};         // s
    double window{1.0};           // s, about two steps of the gait
    double linear_vel{0.12};      // m/s
    double lateral_vel{0.0};      // m/s, the fastest sideways step: along the line although the robot points off it (0: none)
    double angular_vel{0.6};      // rad/s, turning back to the line on the spot
    double turn_angle{0.3};       // rad off the line from which it turns on the spot
    bool turn_through{false};     // a turn on the spot goes on until it's on the line, not only until it's under turn_angle
    double gain{1.5};             // rad/s per rad, walking
    double max_steer{0.3};        // rad/s, walking
    bool realign{true};           // stopped by the collision monitor while off the line: turn back to it on the spot
    double wall_vel{0.0};         // m/s, the fastest sideways step away from a side wall (0: none)
    double wall_clear{0.13};      // m the body's centre line keeps from a wall on one side
    double wall_range{0.30};      // m: between two walls nearer than this, it keeps the middle
    double wall_gain{2.0};        // m/s per m
    double line_offset{0.0};      // rad added to the line, to the left: for a robot that swings to one side on the first step
    bool wall_line{false};        // the line is the direction of the walls nearest to gravity's line
    double wall_line_time{1.5};   // s over which the walls' direction is averaged
    double wall_steer{0.0};       // rad per m: aim this much towards the place between the walls (0: straight along the line)
    double wall_aim{0.2};         // rad, the most of that
    double line_time{1.0};        // s: how fast gravity corrects the line at first; later the line is the climb's average
    double max_time{60.0};        // s of holding the line, after which the commands pass for pass_time
    double pass_time{4.0};        // s
    double stopped_time{0.5};     // s: stopped by the collision monitor for longer than this
    double forget_time{3.0};      // s without a command (a new goal, say), after which a climb starts afresh
  };

  struct Input
  {
    double t{0.0};                // s
    std::array<Vec3, 4> feet;     // front left, front right, back left, back right, in the body's frame (m)
    Vec3 up;                      // the world's up in the body's frame, a unit vector
    double yaw{0.0};              // the robot's heading in a frame that doesn't jump (rad)
    Command command;
    double stopped{0.0};          // s for which the collision monitor has been stopping the robot
    // m from the body's centre line to the nearest thing beside the body, on each side (infinity: nothing seen)
    double left{std::numeric_limits<double>::infinity()}, right{std::numeric_limits<double>::infinity()};
    double walls{std::numeric_limits<double>::quiet_NaN()};      // wallDirection() of a new scan (NaN: no new one)
    double walls_yaw{std::numeric_limits<double>::quiet_NaN()};  // `yaw` when that scan was taken (NaN: as now)
  };

  StraightClimb() = default;
  explicit StraightClimb(const Parameters & parameters)
  : p_(parameters) {}

  // The command to send. `changed()` tells whether it's another one than the input's.
  Command step(const Input & in);
  void reset() {*this = StraightClimb(p_);}

  bool climbing() const {return climbing_;}
  bool changed() const {return changed_;}
  double rise() const {return rise_;}             // m
  double offLine() const {return off_line_;}      // rad, + when the line is to the left
  double aim() const {return aim_;}               // rad, + when it aims to the left of the line, towards the middle
  bool wallLine() const {return on_walls_;}       // the line is the walls'
  double wallStep() const {return wall_step_;}    // m/s, + to the left

private:
  struct Sample
  {
    double t, rise, up_x, up_y;                   // up_x, up_y: the uphill vector in the frame of `yaw`
  };

  double place(const Input & in) const;           // m to go to the left, to the place between the walls
  void readWallLine(const Input & in);

  Parameters p_;
  std::deque<Sample> samples_;
  bool climbing_{false}, changed_{false}, walking_{false}, low_{false}, realign_{false};
  double last_t_{0.0}, low_since_{0.0}, held_{0.0}, pass_until_{-1e18};
  double rise_{0.0}, line_{0.0}, off_line_{0.0}, wall_step_{0.0}, aim_{0.0};
  bool on_walls_{false};
  double walls_line_{0.0};                        // the walls' line of this climb
  double walls_c_{0.0}, walls_s_{0.0};            // the walls' direction in the frame of `yaw`: a mean of its fourfold angle
  double walls_t_{-1e18};
  double straight_until_{-1e18}, turn_since_{-1.0}, no_turn_until_{-1e18};
};

}  // namespace mini_pupper_4_nav_plugins

#endif  // MINI_PUPPER_4_NAV_PLUGINS__STRAIGHT_CLIMB_HPP_
