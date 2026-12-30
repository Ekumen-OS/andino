### Docker

#### Prerequisites

- [Docker Engine](https://docs.docker.com/engine/install/ubuntu/), with the Buildx and Compose plugins (the official packages include them).
- For NVIDIA GPU support, the drivers and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html). *Skip this step if you don't have an NVIDIA graphics card*

#### Quick start

Execute all the commands from the root of the repository.

```sh
docker buildx bake dev
docker compose run --rm dev
```

And inside the container:

```sh
colcon build
source install/setup.bash
ros2 launch andino_description view_andino.launch.py
```

#### Images

All the images are defined in [`docker-bake.hcl`](../docker-bake.hcl) and [`Dockerfile`](./Dockerfile), for ROS 2 Jazzy (the default) and Humble:

| Image | Use |
|---|---|
| `runtime` | Run the robot. It contains the packages already built, without the tools to build them. |
| `test` | Run the tests of the packages. |
| `dev` | Development. The repository is mounted in it, and it has the tools to build and debug the packages. |

They support `amd64` and `arm64` (e.g. a Raspberry Pi), and are built for the architecture of the machine where the command runs.

The dependencies are taken from the `package.xml` files of the packages, so there is no other list to update when one changes. The additional tools of the `dev` image are listed in [`dev-requirements.txt`](./dev-requirements.txt).

#### Building the images

- Build the development image:

```sh
docker buildx bake dev
```

- Build it for Humble:

```sh
docker buildx bake dev-humble
```

- Build another image (`runtime`, `test`), or all of them for all the distros:

```sh
docker buildx bake runtime
docker buildx bake all
```

The images are called `andino:<image>-<ros_distro>`, e.g. `andino:dev-jazzy`.

- **IMPORTANT**: The user of the `dev` image must have the same UID and GID as yours to be able to edit the repository. They are 1000 by default, if yours are different (see `id`) set them:

```sh
USER_UID=$(id -u) USER_GID=$(id -g) docker buildx bake dev
```

#### Running the containers

The containers are defined in [`compose.yaml`](../compose.yaml). Build their image first.

| Service | Image | Command |
|---|---|---|
| Development environment | `dev` | `docker compose run --rm dev` |
| Tests of the packages | `test` | `docker compose run --rm test` |
| RViz, to visualize a robot in the same network | `runtime` | `docker compose run --rm rviz` |

To use Humble, set `ANDINO_ROS_DISTRO`:

```sh
ANDINO_ROS_DISTRO=humble docker compose run --rm dev
```

`ROS_DOMAIN_ID` is taken from the host if it is set.

##### Development environment

- The repository is mounted in `~/ws/src/andino`, so the changes are shared with the host. The rest of the workspace (including the build) is stored in a volume for each distro, so it is kept when the container is removed. To start from scratch, remove it:

  ```sh
  docker compose down --volumes
  ```

  Do it also if you build the image again with other UID or GID.

- To open another terminal in a container that is running:

  ```sh
  docker compose up -d dev
  docker compose exec dev bash
  ```

- The dependencies of the packages are already installed in the image. If you add a new one, build the image again, or install it only in the running container:

  ```sh
  sudo apt update
  rosdep install -i -y --from-paths src
  ```

- The container can use the serial ports, cameras, joysticks and GPUs of the host, even the ones connected while it is running, but not the rest of its devices.

##### Tests

The `test` image contains the code, so build it again after changing it:

```sh
docker buildx bake test
docker compose run --rm test
```

##### Graphical applications

They use the X server of the host with your credentials, which are taken from `XAUTHORITY`. If the applications can't connect to the display and that variable isn't set, set it (e.g. `export XAUTHORITY=~/.Xauthority`).

To use an NVIDIA GPU, add its configuration:

```sh
docker compose -f compose.yaml -f compose.nvidia.yaml run --rm dev
```
