# mini_pupper_4_nav_plugins

Nav2 plugins for the Mini Pupper 4P.

## MapProgressChecker

`mini_pupper_4_nav_plugins::MapProgressChecker` is Nav2's
`SimpleProgressChecker` measured on the robot's pose in the map frame (SLAM),
looked up from TF, instead of the pose the controller server passes in. The
controller server passes the local costmap's pose, which is in `odom`. A legged
robot's odometry integrates the walk it was commanded, so a robot walking in
place or held by an obstacle keeps moving in `odom` and never fails the simple
check; its pose on the SLAM map stays put, so this check fails and Nav2's
recoveries run.

```yaml
controller_server:
  ros__parameters:
    progress_checker_plugins: ["progress_checker"]
    progress_checker:
      plugin: mini_pupper_4_nav_plugins::MapProgressChecker
      required_movement_radius: 0.10
      movement_time_allowance: 8.0
```

Parameters, besides the simple checker's `required_movement_radius` and
`movement_time_allowance`:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `global_frame` | `map` | the frame the pose is measured in |
| `robot_base_frame` | `base_link` | the robot's frame |
| `max_pose_age` | `2.0` | seconds; an older pose is not used |

If the transform cannot be looked up, or the pose is older than
`max_pose_age`, the check passes and restarts its time allowance, and says so
in the log at most every 5 s. A pose that is frozen would otherwise look like a
robot that doesn't move.

The RL walker's Nav2 files use it: `nav2_rl_robot*.yaml` in
`mini_pupper_4_bringup/config` and `nav2_rl_walker.yaml` in
`mini_pupper_4_mujoco/config`.

## MapGoalChecker

`mini_pupper_4_nav_plugins::MapGoalChecker` works like Nav2's
`SimpleGoalChecker`, but measures on the robot's newest pose in the map frame
(SLAM), against the end of the newest plan, and waits for SLAM to confirm it.
Two things make a legged robot "arrive" too early with the simple checker:

- The controller server compares robot and goal in `odom`, and converts the goal
  with the `map -> odom` transform at the plan's time stamp. A correction from
  SLAM is not seen until the next plan.
- A robot held by a step keeps walking in its odometry. Between two corrections
  the map pose follows the odometry, so it arrives too.

So the position counts only once a correction has come in and left the robot
within `xy_goal_tolerance`, or when none has come for `confirm_timeout`. Until
then the controller is given the smaller `approach_xy_tolerance` and walks on
toward the goal, because SLAM only corrects a robot that moves. After that the
robot turns to the goal's heading.

```yaml
controller_server:
  ros__parameters:
    goal_checker_plugins: ["general_goal_checker"]
    general_goal_checker:
      plugin: mini_pupper_4_nav_plugins::MapGoalChecker
      xy_goal_tolerance: 0.10
      yaw_goal_tolerance: 0.35
```

| Parameter | Default | Meaning |
| --- | --- | --- |
| `xy_goal_tolerance` | `0.25` | metres from the goal on the map |
| `yaw_goal_tolerance` | `0.25` | radians from the goal's heading |
| `approach_xy_tolerance` | `0.05` | metres; the controller's tolerance until the position is confirmed |
| `confirm_timeout` | `4.0` | seconds within `xy_goal_tolerance` after which the position counts without a correction |
| `global_frame` | `map` | the frame the pose and the plan are in |
| `odom_frame` | `odom` | the odometry's frame, which SLAM corrects |
| `robot_base_frame` | `base_link` | the robot's frame |
| `plan_topic` | `plan` | the plan whose end is the goal |
| `max_pose_age` | `2.0` | seconds; an older transform is not used |

Without a plan or a recent transform the goal is not reached, and the log says so
at most every 5 s. When only the odometry has arrived, the log gives both
distances. The checker trusts SLAM: it can't notice a map pose that is itself
wrong. SLAM Toolbox corrects at its `minimum_travel_distance` only with
`check_min_dist_and_heading_precisely: true`; otherwise at nearly twice that.

## StraightClimbController

`mini_pupper_4_nav_plugins::StraightClimbController` takes steps straight. It
is a controller around another one (`climb_primary_controller`), as Nav2's rotation
shim is. The primary controller follows the path. A path follower turns as soon
as the path does, also while the hind feet are still on the stairs, and a legged
robot that turns there gets stuck on the last step. So while the front feet
stand higher than the hind feet, this controller sends the robot straight up
instead: forward along the uphill line, or a turn on the spot back to it when it
is far off. When the hind feet are up too, the path has its turn.

| What went wrong on stairs with a turn at the top | What fixes it |
| --- | --- |
| The robot turned with the path while its hind feet were still on the stairs, and got stuck on the last step. | Straight up until the hind feet are up, then the path. |
| On the steps the walk swings to the left. A hind foot caught, and the robot kept correcting beside the wall. | `climb_line_offset: -0.17` aims 10 degrees to the right of straight up, `climb_lateral_vel: 0.08` steps sideways along that line although the nose points off it. |

The line is gravity's, averaged over the climb.
That's a rough direction, because a walking body leans: it can be 10 degrees and
more off. With `climb_wall_line` the lidar corrects it: walls stand parallel or
square to the stairs, so the line is the direction of the walls in sight that is
nearest to gravity's. With `climb_wall_steer` the robot also aims a little towards
the middle between the walls beside it, so that a drift to one side corrects
itself. After ten seconds without walls in sight the line is gravity's again. Leave it off for stairs
that stand crooked to the walls around them. It holds the line in the frame of the
IMU's heading, so `imu/data` needs a heading that follows the gyro.

The feet's positions come from TF (the joint angles) and are seen level through
the IMU. The rise is the height of the lower front foot over the lower hind foot,
averaged over a second. A walking robot always has a foot of each pair on the
ground, so the rise is about 0 on a flat floor, however the body sways, and the
height of the last step until the hind feet have climbed it. A slope across the
robot doesn't count, and neither does the way down.

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "mini_pupper_4_nav_plugins::StraightClimbController"
      climb_primary_controller: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      desired_linear_vel: 0.12     # the primary controller's parameters stay where they are
```

| Parameter | Default | Meaning |
| --- | --- | --- |
| `climb_primary_controller` | Regulated Pure Pursuit | the controller that follows the path |
| `climb_rise_on` | `0.008` | metres the front feet stand higher than the hind feet when a climb begins |
| `climb_rise_off` | `0.005` | metres under which it ends, after 0.3 s |
| `climb_linear_vel` | `0.12` | m/s, the slowest walk up |
| `climb_lateral_vel` | `0.0` | m/s, the fastest step sideways: with it the robot walks along the line although it points a little off it |
| `climb_gain` | `1.5` | rad/s of turning per radian off the line, while walking |
| `climb_max_steer` | `0.3` | rad/s, the most of that |
| `climb_wall_line` | `false` | take the line from the walls |
| `climb_wall_steer` | `0.0` | radians to aim off the line per metre off the middle between the walls |
| `climb_wall_aim` | `0.2` | radians, the most of that |
| `climb_wall_range` | `0.30` | metres within which something beside the body is a wall |
| `climb_wall_clear` | `0.13` | metres the body's centre line keeps from a wall that stands on one side only |
| `climb_scan_topic` | `scan` | the level scan the walls are read from |
| `climb_line_offset` | `0.0` | radians added to the line, to the left (negative: to the right), for a robot that swings to one side on the steps: measure its side and size on your robot. Left off for 4 s after the collision monitor stops the robot |
| `climb_angular_vel` | `0.6` | rad/s, the turn on the spot back to the line |
| `climb_turn_angle` | `0.3` | radians off the line from which it turns on the spot |
| `climb_turn_through` | `false` | carry such a turn through to the line, for 5 s at most; otherwise it ends as soon as the robot is under `climb_turn_angle` |
| `climb_max_time` | `60.0` | seconds of climbing after which the primary controller gets a turn |
| `climb_pass_time` | `4.0` | seconds of that turn |
| `climb_foot_frames` | `front_left_leg_lower_link`, ... | the TF frames that carry the feet: front left, front right, back left, back right |
| `climb_foot_offset` | `[0.04225, 0.04225, 0.0]` | metres, the foot in each of these frames |

Stops and back-ups pass unchanged. When the collision monitor stops the robot on
a step (`collision_monitor_state`), it turns to the line, or, if it is on the line
already, the primary controller gets its turn. Without a recent `imu/data` or leg
transform the primary controller's commands pass, and the log says so. The log
has a line at each change, and `straight_climb` (`std_msgs/Float32MultiArray`)
gives the state in every pass: climbing (1 or 0), the rise in mm, the angle to the
line in degrees, command replaced (1 or 0); then the metres to the left and right
wall, the sideways step, the walls' direction from the nose and the aim off the
line in degrees, and whether the line is the walls' (1 or 0).

`nav2_rl_robot_climb.yaml` in `mini_pupper_4_bringup/config` uses it with both settings;
start the robot with `NAV=climb bash start_robot.sh`. The other settings above are off there.

## Build

```bash
colcon build --packages-select mini_pupper_4_nav_plugins
```

It needs Nav2's development headers (`nav2_core`, `nav2_controller`,
`nav2_costmap_2d`, `nav2_msgs`, `nav2_util`), which the Jazzy Nav2 packages install.
