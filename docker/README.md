### Docker

#### Prerequisites

- [Docker Engine](https://docs.docker.com/engine/install/ubuntu/), with the Buildx and Compose plugins (the official packages include them).

#### Quick start

Execute all the commands from the root of the repository.

```sh
docker buildx bake andino-dev
export COMPOSE_FILE=compose.yaml:compose.dev.yaml
docker compose run --rm andino bash
```

And inside the container:

```sh
colcon build
source install/setup.bash
ros2 launch andino_description view_andino.launch.py
```

#### Images

The images are defined in [`docker-bake.hcl`](../docker-bake.hcl) and [`Dockerfile`](./Dockerfile), for ROS 2 Jazzy:

| Image | Content |
|---|---|
| `andino-dev` | The code of the packages, the packages and their tests already built, and the tools to build, test and debug them. |
| `andino` | Only the packages already built and what they need to run. |

They support `amd64` and `arm64` (e.g. a Raspberry Pi), and are built for the architecture of the machine where the command runs.

The dependencies are taken from the `package.xml` files of the packages, so there is no other list to update when one changes. The additional tools of the `andino-dev` image are listed in [`dev-requirements.txt`](./dev-requirements.txt).

#### Building the images

- Build the development image:

```sh
docker buildx bake andino-dev
```

- Build the production image:

```sh
docker buildx bake andino
```

- **IMPORTANT**: The user of the `andino-dev` image must have the same UID and GID as yours to be able to edit the repository. They are 1000 by default, if yours are different (see `id`) set them:

```sh
USER_UID=$(id -u) USER_GID=$(id -g) docker buildx bake andino-dev
```

##### Using another version of ROS 2

Jazzy is the only version supported by the images. To try another one, change the base image in the [`Dockerfile`](./Dockerfile), e.g. for Humble:

```dockerfile
FROM ros:humble-ros-core AS base
```

It is the only change needed. Then, remove the workspace of the previous version and build the images again:

```sh
docker compose -f compose.yaml -f compose.dev.yaml down --volumes
docker buildx bake andino andino-dev
```

#### Running the containers

The containers are defined in [`compose.yaml`](../compose.yaml), with a service for each part of the system:

| Service | What it launches | Command |
|---|---|---|
| `andino` | The robot: description, control, lidar and camera | `docker compose up andino` |
| `rviz` | RViz, to visualize a robot in the same network | `docker compose up rviz` |

They use the `andino` image, so build it first. To use other launch arguments, or to run something else, add the command:

```sh
docker compose run --rm andino ros2 launch andino_bringup andino_robot.launch.py include_imu:=True
```

`ROS_DOMAIN_ID` is taken from the host if it is set.

##### Development

[`compose.dev.yaml`](../compose.dev.yaml) makes the same services use the `andino-dev` image, with the repository mounted in it. Select it once in each terminal:

```sh
export COMPOSE_FILE=compose.yaml:compose.dev.yaml
```

Then, `docker compose run --rm andino bash` opens a terminal in the development environment (run it again to open more, they share the workspace), and `docker compose up` launches what you have built there.

- The repository is mounted in `~/ws/src/andino`, so the changes are shared with the host. The rest of the workspace (including the build) is stored in a volume, which starts with the packages built in the image and is kept when the container is removed. To start from scratch, remove it:

  ```sh
  docker compose down --volumes
  ```

  Do it also if you build the image again with other UID or GID.

- The dependencies of the packages are already installed in the image. If you add a new one, build the image again, or install it only in the running container:

  ```sh
  sudo apt update
  rosdep install -i -y --from-paths src
  ```

- The container can use the serial ports, cameras, joysticks and GPUs of the host, even the ones connected while it is running, but not the rest of its devices.

##### Tests

Run them in the development environment, after building the packages:

```sh
colcon build
colcon test --event-handlers console_direct+ --return-code-on-test-failure
```

The `andino-dev` image also contains the code and the tests already built, so CI runs them without mounting the repository:

```sh
docker run --rm andino-dev colcon test --event-handlers console_direct+ --return-code-on-test-failure
```

##### Graphical applications

They use the X server of the host with your credentials, which are taken from `XAUTHORITY`. If the applications can't connect to the display and that variable isn't set, set it (e.g. `export XAUTHORITY=~/.Xauthority`).
