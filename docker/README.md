# Docker Environment

This directory contains the Docker images and the Docker Compose configuration to run Andino, and to develop and test its ROS 2 packages.

The images have ROS 2 Jazzy and all the dependencies of the packages, so there is no need to install anything on your host machine except Docker. The firmware has its own environment, see its [README](../andino_firmware/docker/README.md).

---

## Directory Layout

- **`Dockerfile`**: Definition of the images, with a stage for each one.
- **`docker-bake.hcl`**: Docker Bake configuration that builds the images.
- **`compose.yaml`**: Docker Compose configuration with the services that launch each part of the system.
- **`compose.dev.yaml`**: Additional configuration that makes the services use the development image and mounts the repository in it.
- **`dev-requirements.txt`**: Development tools installed in the development image.
- **`entrypoint.sh`**: Entrypoint of the images, which sources ROS 2 and the packages.

---

## Prerequisites

- [Docker](https://docs.docker.com/get-docker/)
- [Docker Compose](https://docs.docker.com/compose/install/) and [Buildx](https://docs.docker.com/build/install-buildx/) (the official Docker packages include them)

---

## Images

| Image | Content |
|-------|---------|
| `andino` | Production image: only the packages already built and what they need to run |
| `andino-dev` | Development image: the code of the packages, the packages and their tests already built, and the tools to build, test and debug them |

They support `amd64` and `arm64` (e.g. a Raspberry Pi), and are built for the architecture of the host machine.

The dependencies are taken from the `package.xml` files of the packages, so there is no other list to update when one changes.

---

## Quick Start

Execute all the commands in this document from the **root of the repository** (the parent of this directory).

### 1. Build the Docker Image
To build the development image:
```bash
docker buildx bake -f docker/docker-bake.hcl andino-dev
```

The user of this image must have the same UID and GID as yours to be able to edit the repository. They are 1000 by default, if yours are different (see `id`) set them:
```bash
USER_UID=$(id -u) USER_GID=$(id -g) docker buildx bake -f docker/docker-bake.hcl andino-dev
```

### 2. Select the Development Configuration
To use the development image, execute this once in each terminal:
```bash
export COMPOSE_FILE=docker/compose.yaml:docker/compose.dev.yaml
```

### 3. Open a Terminal in the Container
```bash
docker compose run --rm andino bash
```
Run it again to open more terminals, they share the workspace.

### 4. Build the Packages
Inside the container:
```bash
colcon build
source install/setup.bash
```

### 5. Run the Tests
Inside the container:
```bash
colcon test --event-handlers console_direct+ --return-code-on-test-failure
```

### 6. Visualize the Robot Model
Inside the container:
```bash
ros2 launch andino_description view_andino.launch.py
```

---

## Running the Robot

The services are named after what they launch:

| Service | What it launches |
|---------|------------------|
| `andino` | The robot: description, control, lidar and camera |
| `rviz` | RViz, to visualize a robot in the same network |

By default they use the production image. To build it:
```bash
docker buildx bake -f docker/docker-bake.hcl andino
```

To launch the robot:
```bash
docker compose -f docker/compose.yaml up andino
```

To visualize it, in the same computer or in another one:
```bash
docker compose -f docker/compose.yaml up rviz
```

To use other launch arguments, or to run something else, add the command:
```bash
docker compose -f docker/compose.yaml run --rm andino ros2 launch andino_bringup andino_robot.launch.py include_imu:=True
```

`ROS_DOMAIN_ID` is taken from the host machine if it is set.

With the development configuration selected (see the [Quick Start](#quick-start)), the same services launch the packages that you have built in the workspace.

---

## Development Environment

### Workspace

The repository is mounted in `~/ws/src/andino`, so the changes are shared with the host machine. The rest of the workspace, including the build, is stored in a named Docker volume (`andino_workspace`). It starts with the packages built in the image, and is kept when the container is removed.

To start from scratch, remove the volume. Do it also after building the image with other UID or GID:
```bash
docker compose -f docker/compose.yaml -f docker/compose.dev.yaml down --volumes
```

### Dependencies

If you add a dependency to a package, build the image again, or install it only in the running container:
```bash
sudo apt update
rosdep install -i -y --from-paths src
```

### Devices

The container can use the serial ports, cameras, joysticks and GPUs of the host machine, even the ones connected while it is running, but not the rest of its devices.

### Graphical Applications

They use the X server of the host machine with your credentials, which are taken from `XAUTHORITY`. If the applications can't connect to the display and that variable isn't set, set it:
```bash
export XAUTHORITY=~/.Xauthority
```

---

## Tests in the CI

The development image contains the code and the tests already built, so the CI runs them without mounting the repository. To do the same:
```bash
docker run --rm andino-dev colcon test --event-handlers console_direct+ --return-code-on-test-failure
```

---

## Using Another Version of ROS 2

Jazzy is the only version supported by the images. To try another one, change the base image in the [`Dockerfile`](./Dockerfile), e.g. for Humble:
```dockerfile
FROM ros:humble-ros-core AS base
```

It is the only change needed. Then, remove the workspace of the previous version and build the images again:
```bash
docker compose -f docker/compose.yaml -f docker/compose.dev.yaml down --volumes
docker buildx bake -f docker/docker-bake.hcl andino andino-dev
```
