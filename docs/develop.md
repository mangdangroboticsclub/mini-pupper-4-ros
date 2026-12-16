# Develop in a container

Everything here runs in Docker; you don't need ROS 2 on your computer. There are three containers to choose from:

- **the workstation image with your `src/` mounted:** the MuJoCo stack, ready in a minute. Use it for anything in the
  stack;
- **VS Code's dev container:** the Gazebo simulation, for the Gazebo packages. It has no MuJoCo;
- **the workstation image built yourself,** when you change what the image installs.

## The workstation image with your source

From the repository's root (on Windows, give the full path of the `src` folder):

```bash
docker run -it --rm --name mp4 -p 127.0.0.1:6082:6082 -e NOVNC_BIND=0.0.0.0 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST --mount type=bind,source="$(pwd)/src",target=/home/ros_user/ros2_ws/src ghcr.io/mangdangroboticsclub/mini-pupper-4-ros-workstation
```

Your `src/` replaces the image's copy of the packages. Build it in the container:

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

Build without `--symlink-install`: the image's own build was made without it, and a symlinked build on top of it
doesn't work reliably. The build stays in the container and goes with it; your source stays on your computer.

Open more terminals into the same container with:

```bash
docker exec -it mp4 /entrypoint.sh
```

Then run the stack as in the [README](../Readme.md#try-it-in-simulation), or the layers one at a time as in
[`mini_pupper_4_bringup`](../src/mini_pupper_4_bringup/README.md#assemble-the-stack-in-simulation).

## Run the tests

The C++ and CMake packages' tests run through colcon:

```bash
colcon test
colcon test-result --verbose
```

The Python packages' tests run with pytest, one package at a time:

```bash
python3 -m pytest src/mini_pupper_4_bringup/test
```

The same works for `mini_pupper_4_mujoco` and `mini_pupper_4_rl_walker`. The driver's tests also need a checkout of
`mini-pupper-4-rl`: see [its README](../src/mini_pupper_4_driver/README.md).

## VS Code's dev container

The repository's `.devcontainer/devcontainer.json` builds a development image with Gazebo Sim and `ros2_control`, and
mounts your `src/`. [The robot in Gazebo](gazebo.md) says how to open it and
what runs there. It doesn't have MuJoCo or the learned walker's runtime, so the stack's launch files fail in it; use the
workstation image for those.

In it, `build_ws` imports the third-party packages listed in `.devcontainer/minipupper.repos` (the lidar's driver), installs the workspace's
declared dependencies and builds it. After changing what the image installs, run **Dev Containers: Rebuild Container
Without Cache**:

| To add | Edit |
| --- | --- |
| A system or ROS package | `.devcontainer/Dockerfile.base` |
| A Python package | `.devcontainer/requirements.txt` |
| A third-party ROS repository | `.devcontainer/minipupper.repos` |

## Build the workstation image yourself

The workstation image is built from `.devcontainer/Dockerfile.workshop`, which lists what it installs. From the
repository's root:

```bash
docker build -f .devcontainer/Dockerfile.workshop -t mini-pupper-4-ros-workstation .
```

It took about 25 minutes on our computer. Then use `mini-pupper-4-ros-workstation` in place of the published image's
name in the `docker run` lines.

## The browser desktop

`start_vnc` starts the desktop that RViz draws on (`setup_check` starts it too) and prints its address; the Gazebo
desktop it also mentions, on port 6080, is the dev container's. It has no
password: the `-p 127.0.0.1:6082:6082` in the `docker run` lines keeps it to your own computer. When it doesn't open,
its logs are in `~/.ros/log/`: `rviz-Xvfb.log`, `rviz-x11vnc.log` and `rviz-websockify.log`.
