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

## Build

```bash
colcon build --packages-select mini_pupper_4_nav_plugins
```

It needs Nav2's development headers (`nav2_core`, `nav2_controller`,
`nav2_util`), which the Jazzy Nav2 packages install.
