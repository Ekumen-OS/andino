# Development Guide

This guide explains how to build the Docker images of Andino and launch its stack in your computer. The only requirement is [Docker](../docker/README.md#prerequisites).

Execute all the commands from the **root of the repository**. For more details about the containers, see the [`docker` README](../docker/README.md).

---

## Build the Images

There are two images: `andino-dev`, with the code and the development tools, and `andino`, which only has what is needed to run the robot.

To build the development image:
```bash
docker buildx bake -f docker/docker-bake.hcl andino-dev
```

If your UID and GID aren't 1000 (see `id`), set them to be able to edit the repository from the container:
```bash
USER_UID=$(id -u) USER_GID=$(id -g) docker buildx bake -f docker/docker-bake.hcl andino-dev
```

To build the production image:
```bash
docker buildx bake -f docker/docker-bake.hcl andino
```

---

## Build the Packages

Select the development configuration, which mounts the repository in the containers. The rest of the commands in this guide need it, so execute this once in each terminal:
```bash
export COMPOSE_FILE=docker/compose.yaml:docker/compose.dev.yaml
```

Build the packages, and do it again after changing the code:
```bash
docker compose run --rm andino colcon build
```

Run the tests:
```bash
docker compose run --rm andino colcon test --event-handlers console_direct+ --return-code-on-test-failure
```

To work inside the container instead, open a terminal in it:
```bash
docker compose run --rm andino bash
```

---

## Launch the Stack

### Without the Robot

To visualize the model of the robot and move its joints:
```bash
docker compose run --rm andino ros2 launch andino_description view_andino.launch.py
```

The complete stack needs the hardware of the robot. To use it without a robot, see the simulation in [`andino_gz`](https://github.com/Ekumen-OS/andino_gz).

### With the Robot Connected to Your Computer

1. Connect the microcontroller (and the lidar and the camera, if you are going to use them) to your computer, and [configure the USB port names](../andino_hardware/README.md#usb-port-name-configuration). The microcontroller needs the [firmware](../andino_firmware/README.md).

2. Launch the stack:
   ```bash
   docker compose up andino
   ```

   If the lidar or the camera aren't connected, disable them:
   ```bash
   docker compose run --rm andino ros2 launch andino_bringup andino_robot.launch.py include_rplidar:=False include_camera:=False
   ```

3. In another terminal, visualize the robot in RViz:
   ```bash
   docker compose up rviz
   ```

4. In another terminal, move the robot with the keyboard. Lift its wheels off the ground first:
   ```bash
   docker compose run --rm andino ros2 launch andino_bringup teleop_keyboard.launch.py
   ```

To stop everything:
```bash
docker compose --profile '*' down
```

### With the Production Image

To launch what runs on the robot, without mounting the repository, use only the main configuration:
```bash
docker compose -f docker/compose.yaml up andino
```
