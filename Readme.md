# Mini Pupper 4P ROS 2

The ROS 2 Jazzy stack for the Mini Pupper 4P: walking, odometry, lidar SLAM and Nav2 navigation, the same in a MuJoCo
simulation and on the robot. Walking is a choice behind one `cmd_vel`: a learned walking policy (the default) or the
classic Stanford trot. On the robot it all starts with one command on its Raspberry Pi, and a laptop watches it and
sends it goals in RViz.

<table>
<tr>
<td align="center" width="50%"><img src="docs/media/course_sim.gif" alt="The simulated robot crossing the course and climbing onto the platform, below the map it builds"></td>
<td align="center" width="50%"><img src="docs/media/robot_map_course.gif" alt="The robot finding its way through a walled course, beside the map it builds in RViz"></td>
</tr>
<tr>
<td align="center">In simulation</td>
<td align="center">On the robot</td>
</tr>
</table>

## Try it in simulation

You need Docker, on an Intel or AMD computer or an Apple Silicon Mac. The workstation image has ROS 2 Jazzy, MuJoCo,
SLAM Toolbox, Nav2 and RViz2 in the browser, with this repository built. On your computer:

```bash
docker run -it --rm -p 127.0.0.1:6082:6082 -e NOVNC_BIND=0.0.0.0 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ghcr.io/mangdangroboticsclub/mini-pupper-4-ros-workstation
```

Then, in the container's terminal:

```bash
start_vnc
ros2 launch mini_pupper_4_bringup stack.launch.py gait:=rl spawn:=left_top
```

`start_vnc` starts the desktop that RViz draws on. Open
<http://localhost:6082/vnc.html?autoconnect=true&resize=scale>: RViz draws the map as the robot builds it. When the
launch has printed `Managed nodes are active` twice (SLAM, then navigation), give the robot a goal with
**2D Goal Pose**. `Ctrl-C` stops the stack. `setup_check`, run in place of the launch line, reports whether this
computer runs the simulation at full speed.

`NOVNC_BIND=0.0.0.0` lets the browser reach the container's desktop, and `-p 127.0.0.1:6082:6082` keeps it to this
computer; `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` keeps the container's ROS nodes to themselves.

## Learn it step by step

[The ROS tutorial](https://mangdangroboticsclub.github.io/mini-pupper-4-docs/tutorials/ros/) builds the stack one layer
at a time in this image, with a check after each layer, then runs it on the robot. The
[ROS 2 developer docs](https://mangdangroboticsclub.github.io/mini-pupper-4-docs/docs/ros/) describe its architecture:
every node, topic and frame, and why it is built this way.

## Run it on a robot

The [Mini Pupper 4P Pi image](https://github.com/mangdangroboticsclub/mini-pupper-4-pi-image) is this stack installed on
Ubuntu 24.04 for the robot's Raspberry Pi 5: flash it, then start the robot with one command. A laptop with the
workstation image shows it live in RViz with `robot_link <the robot's address>`. Setting up a Pi yourself, the start
script's options and the link: [`mini_pupper_4_bringup`](src/mini_pupper_4_bringup/README.md#start-the-robot-with-one-command).

## The packages

| Package | What it does |
| --- | --- |
| [`mini_pupper_4_bringup`](src/mini_pupper_4_bringup/README.md) | The stack, one layer per launch file, with a check for each; the one-command robot start |
| [`mini_pupper_4_mujoco`](src/mini_pupper_4_mujoco/README.md) | The simulated robot and the walled courses in MuJoCo, and scored test runs |
| [`mini_pupper_4_driver`](src/mini_pupper_4_driver/README.md) | The robot's servo board and IMU on ROS topics, the same as the simulator's |
| [`mini_pupper_4_rl_walker`](src/mini_pupper_4_rl_walker/README.md) | The learned walker and get-up behind `cmd_vel` |
| [`mini_pupper_4_policies`](src/mini_pupper_4_policies/README.md) | The trained walking and get-up policies |
| [`mini_pupper_4_navigation`](src/mini_pupper_4_navigation/README.md) | The SLAM launch file the stack uses, and the Gazebo maze's navigation |
| [`mini_pupper_4_nav_plugins`](src/mini_pupper_4_nav_plugins/README.md) | A Nav2 progress checker that follows the robot's pose on the SLAM map |
| [`mini_pupper_4_description`](src/mini_pupper_4_description/README.md) | The robot's URDF and frames |
| [`mini_pupper_4_control`](src/mini_pupper_4_control/README.md) | The classic Stanford trot |
| [`mini_pupper_4_gazebo`](src/mini_pupper_4_gazebo/README.md) | The robot in Gazebo Sim (the repository's earlier simulation) |

## Develop

Edit the source in a container that mounts it, then build and test:

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

[Develop in a container](docs/develop.md) says how to run the tests.

It also has the ways to get such a container: the workstation image with `src/`
mounted, VS Code's Dev Containers, or building the image yourself.

## What is where

```
src/                 the ROS 2 packages (above)
.devcontainer/       the Dockerfiles of the workstation image and the dev container, the
                     Dev Containers profiles, and the scripts installed in them
docs/                developing in a container, the Gazebo simulation, media
```
