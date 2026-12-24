// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "mini_pupper_4_nav_plugins/straight_climb.hpp"

using mini_pupper_4_nav_plugins::Command;
using mini_pupper_4_nav_plugins::StraightClimb;
using mini_pupper_4_nav_plugins::Vec3;

namespace
{
constexpr double kRate = 10.0;      // Hz, the controller's

// a robot on ground this high (m) under its front, hind and left feet
struct Robot
{
  double front{0.0}, hind{0.0}, left{0.0}, nose_up{0.0}, uphill{0.0}, yaw{0.0}, stopped{0.0};
  double wall_left{std::numeric_limits<double>::infinity()}, wall_right{std::numeric_limits<double>::infinity()};

  StraightClimb::Input input(double t, const Command & cmd) const
  {
    StraightClimb::Input in;
    in.t = t;
    const double s = std::sin(nose_up), c = std::cos(nose_up);
    in.up = {s * std::cos(uphill), s * std::sin(uphill), c};
    const double ground[4] = {front + left, front, hind + left, hind};
    const double x[4] = {0.07, 0.07, -0.07, -0.07}, y[4] = {0.05, -0.05, 0.05, -0.05};
    for (int i = 0; i < 4; ++i) {
      // the point of the body's vertical line through (x, y) that is this high, seen level
      in.feet[i] = {x[i], y[i], (ground[i] - 0.08 - in.up.x * x[i] - in.up.y * y[i]) / in.up.z};
    }
    in.yaw = yaw;
    in.command = cmd;
    in.stopped = stopped;
    in.left = wall_left;
    in.right = wall_right;
    return in;
  }
};

struct Walk
{
  StraightClimb rule;
  double t{0.0};

  Command operator()(double seconds, const Robot & robot, const Command & cmd)
  {
    Command out;
    for (int i = 0; i < std::lround(seconds * kRate); ++i, t += 1.0 / kRate) {
      out = rule.step(robot.input(t, cmd));
    }
    return out;
  }
};

const Command kWalk{0.12, 0.0, 0.0}, kTurn{0.0, 0.0, 0.6};

Robot onStairs()
{
  Robot r;
  r.front = 0.03;
  r.nose_up = 0.2;
  return r;
}
}  // namespace

TEST(StraightClimb, FlatFloorPassesWhateverTheBodyDoes)
{
  Walk run;
  Robot r;
  r.nose_up = 0.12;
  run(5.0, r, kTurn);
  EXPECT_FALSE(run.rule.climbing());
  EXPECT_FALSE(run.rule.changed());
  EXPECT_NEAR(run.rule.rise(), 0.0, 1e-9);
}

TEST(StraightClimb, ASlopeAcrossTheRobotDoesNotCount)
{
  Walk run;
  Robot r;
  r.left = 0.03;
  run(3.0, r, kWalk);
  EXPECT_FALSE(run.rule.climbing());
}

TEST(StraightClimb, GoesStraightUntilTheHindFeetAreUp)
{
  Walk run;
  Command c = run(2.0, onStairs(), kTurn);
  EXPECT_TRUE(run.rule.changed());
  EXPECT_DOUBLE_EQ(c.vx, 0.12);
  EXPECT_NEAR(c.wz, 0.0, 1e-6);
  Robot last;                       // the body is level again, the hind feet still a step down
  last.front = 0.010;
  c = run(3.0, last, kTurn);
  EXPECT_DOUBLE_EQ(c.vx, 0.12);
  c = run(1.6, Robot(), kTurn);
  EXPECT_FALSE(run.rule.climbing());
  EXPECT_DOUBLE_EQ(c.vx, 0.0);
  EXPECT_DOUBLE_EQ(c.wz, 0.6);
}

TEST(StraightClimb, TurnsBackOnTheSpotWhenFarOffTheLine)
{
  Walk run;
  Robot r = onStairs();
  run(2.0, r, kWalk);
  r.yaw = 0.5;
  r.uphill = -0.5;                  // the stairs stay where they are
  const Command c = run(0.2, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vx, 0.0);
  EXPECT_DOUBLE_EQ(c.wz, -0.6);
}

TEST(StraightClimb, WalksAlongTheLineWhenPointingOffIt)
{
  StraightClimb::Parameters p;
  p.lateral_vel = 0.08;
  Walk run;
  run.rule = StraightClimb(p);
  Robot r = onStairs();
  run(2.0, r, kWalk);
  r.yaw = 0.2;
  r.uphill = -0.2;
  const Command c = run(0.2, r, kWalk);
  EXPECT_NEAR(std::atan2(c.vy, c.vx), -0.2, 1e-6);
  EXPECT_DOUBLE_EQ(c.vx, 0.12);
}

TEST(StraightClimb, StopsAndBackingUpPass)
{
  Walk run;
  run(2.0, onStairs(), kWalk);
  EXPECT_DOUBLE_EQ(run(1.0, onStairs(), {0.0, 0.0, 0.0}).vx, 0.0);
  EXPECT_DOUBLE_EQ(run(1.0, onStairs(), {-0.08, 0.0, 0.0}).vx, -0.08);
  EXPECT_FALSE(run.rule.changed());
}

TEST(StraightClimb, StoppedByTheMonitorTurnsToTheLineThenGivesWay)
{
  Walk run;
  Robot r = onStairs();
  run(2.0, r, kWalk);
  r.stopped = 1.0;
  r.yaw = 0.2;                      // under turn_angle, so it would walk on into what stops it
  r.uphill = -0.2;
  EXPECT_DOUBLE_EQ(run(0.1, r, kWalk).wz, -0.6);
  r.stopped = 0.0;                  // the turn ends the stop, and goes on to the line all the same
  r.yaw = 0.1;
  r.uphill = -0.1;
  EXPECT_DOUBLE_EQ(run(0.5, r, kWalk).wz, -0.6);
  r.stopped = 1.0;
  r.yaw = r.uphill = 0.0;
  run(0.2, r, kTurn);
  EXPECT_TRUE(run.rule.climbing());
  EXPECT_FALSE(run.rule.changed());
}

TEST(StraightClimb, KeepsTheLineOfTheClimbWhenTwisted)
{
  Walk run;
  run(10.0, onStairs(), kWalk);
  Robot r = onStairs();
  r.yaw = 1.0;                      // twisted by a slip: uphill is felt where the nose points
  run(5.0, r, kWalk);
  EXPECT_LT(run.rule.offLine(), -0.5);
}

TEST(StraightClimb, ANewGoalStartsAfresh)
{
  Walk run;
  run(2.0, onStairs(), kTurn);
  run.t += 5.0;
  run(0.1, Robot(), kTurn);
  EXPECT_FALSE(run.rule.climbing());
  EXPECT_FALSE(run.rule.changed());
}

TEST(StraightClimb, PassesForAWhileWhenHeldForLong)
{
  Walk run;
  run(59.0, onStairs(), kTurn);
  EXPECT_TRUE(run.rule.changed());
  run(3.0, onStairs(), kTurn);
  EXPECT_FALSE(run.rule.changed());
  run(4.0, onStairs(), kTurn);
  EXPECT_TRUE(run.rule.changed());
}

TEST(StraightClimb, StoppedOffTheLineGivesWayWhenItDoesNotTurnBack)
{
  StraightClimb::Parameters p;
  p.realign = false;
  Walk run;
  run.rule = StraightClimb(p);
  Robot r = onStairs();
  run(2.0, r, kWalk);
  r.yaw = 0.2;
  r.uphill = -0.2;
  r.stopped = 1.0;
  run(0.2, r, kWalk);
  EXPECT_FALSE(run.rule.changed());
}

TEST(StraightClimb, StepsAwayFromAWallOnOneSide)
{
  StraightClimb::Parameters p;
  p.wall_vel = 0.08;
  Walk run;
  run.rule = StraightClimb(p);
  Robot r = onStairs();
  r.wall_left = 0.06;
  Command c = run(2.0, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vx, 0.12);
  EXPECT_DOUBLE_EQ(c.vy, -0.08);
  r.wall_left = 0.11;
  c = run(0.1, r, kWalk);
  EXPECT_NEAR(c.vy, -0.04, 1e-9);
  r.wall_left = 0.20;                 // far enough
  c = run(0.1, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vy, 0.0);
  r.wall_left = std::numeric_limits<double>::infinity();
  r.wall_right = 0.05;
  c = run(0.1, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vy, 0.08);
}

TEST(StraightClimb, KeepsTheMiddleBetweenTwoWalls)
{
  StraightClimb::Parameters p;
  p.wall_vel = 0.08;
  Walk run;
  run.rule = StraightClimb(p);
  Robot r = onStairs();
  r.wall_left = 0.15;
  r.wall_right = 0.20;
  Command c = run(2.0, r, kWalk);
  EXPECT_NEAR(c.vy, -0.05, 1e-9);
  r.wall_left = 0.18;                 // within a centimetre of the middle
  r.wall_right = 0.17;
  c = run(0.1, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vy, 0.0);
}

TEST(StraightClimb, NoStepAwayFromAWallOnTheFlatOrWithoutTheSetting)
{
  StraightClimb::Parameters p;
  p.wall_vel = 0.08;
  Walk run;
  run.rule = StraightClimb(p);
  Robot r;
  r.wall_left = 0.05;
  Command c = run(2.0, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vy, 0.0);
  Walk plain;
  r = onStairs();
  r.wall_left = 0.05;
  c = plain(2.0, r, kWalk);
  EXPECT_DOUBLE_EQ(c.vy, 0.0);
}
