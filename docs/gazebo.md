# The robot in Gazebo

Before the MuJoCo stack, this repository simulated the Mini Pupper 4P in Gazebo Sim, walking with the classic
Stanford trot. That simulation still builds and runs in the repository's VS Code dev container. The MuJoCo stack (the
learned walker, SLAM and Nav2 as on the robot) runs in the workstation image instead: see the
[README](../Readme.md#try-it-in-simulation).

## Open the dev container

You need [Visual Studio Code](https://code.visualstudio.com/) with Microsoft's **Dev Containers** extension, and
Docker.

1. Clone this repository and open it in VS Code.
2. Run **Dev Containers: Reopen in Container** from the Command Palette and select **Mini Pupper 4 - Portable
   Simulation**. (The two "Robot LAN" profiles in the list are from the repository's earlier way of reaching a robot;
   the Mini Pupper 4P is reached with `robot_link` from the workstation image.)
3. Wait for the image to build and for `build_ws` to build the workspace. The first time takes a while: the image
   alone took about 23 minutes on our computer.
4. Open **Terminal → New Terminal**.

Your `src/` folder is mounted in the container at `~/ros2_ws/src`, so edits survive rebuilding the container. Two
desktops open in the browser: Gazebo at <http://localhost:6080/vnc.html?autoconnect=true&resize=scale> and RViz2 at
<http://localhost:6082/vnc.html?autoconnect=true&resize=scale>. If a page doesn't load, forward its port in VS Code's
**Ports** panel. The desktops have no password: keep them to your own computer.

## Look at the robot

```bash
ros2 launch mini_pupper_4_gazebo gazebo.launch.py run_immediately:=true rviz:=true
```

Gazebo shows the robot in its world and RViz2 its model. Nothing controls the joints in this launch, so the robot
sinks to the ground when the physics runs; the next launch walks it. `Ctrl-C` stops it.

## Walk with the Stanford trot

```bash
ros2 launch mini_pupper_4_control stanford.launch.py rviz:=true
```

When Gazebo is up, check from a second terminal that both controllers are `active`:

```bash
ros2 control list_controllers
```

Then drive it, either from a topic:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.08}, angular: {z: 0.0}}"
```

or, instead, from the keyboard (click the terminal to give it focus, and use the keys it prints):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.08 -p turn:=0.5
```

The robot walks while commands keep coming, at least every 0.5 seconds, and goes back to standing when they stop. The
same `stanford_locomotion` node is the `gait:=classic` of the MuJoCo stack. The
[control package](../src/mini_pupper_4_control/README.md) has its parameters, and the
[Gazebo package](../src/mini_pupper_4_gazebo/README.md) the world and the launch options.

Type the keys into the terminal running the keyboard tool, not into the noVNC window. For SLAM and Nav2 in the
Gazebo maze, see the [navigation package](../src/mini_pupper_4_navigation/README.md).
