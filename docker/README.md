### Docker

#### Prerequisites

It is a requirement to have `docker engine` already installed in the host machine.

* See [Docker Installation Guide](https://docs.docker.com/engine/install/ubuntu/)

For NVIDIA GPU support, `nvidia-container-toolkit` should be installed. *Skip this step if you don't have an NVIDIA graphics card*


* Make sure you have the drivers installed:
  ```sh
  nvidia-smi
  ```
* See [NVIDIA Container Toolkit Installation Guide](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html)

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

Execute the commands from the root of the repository.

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

#### Running the tests

```sh
docker buildx bake test
docker run --rm andino:test-jazzy
```

The `test` image contains the code, so build it again after changing it.

#### Running the development container

- Run a docker container:

```sh
./docker/run.sh
```

To run Humble:

```sh
./docker/run.sh --ros_distro humble
```

- **IMPORTANT**: If you are using nvidia drivers add the `--use_nvidia` flag:

```sh
./docker/run.sh --use_nvidia
```

You can also set specific image and container names:

```sh
./docker/run.sh --use_nvidia -i my_fancy_image_name -c my_fancy_container_name
```

- The dependencies of the packages are already installed in the image. If you add a new one, build the image again, or install it only in the running container:

  ```sh
  sudo apt update
  rosdep install -i -y --from-paths src
  ```

Note that the repository is mounted into a workspace. That is convenient if you
are working in a single repository project. Note that for multi-repository
workspace you should use another tool like vcs-tool to control via a `.repos`
file the repositories in your workspace.

- To build:

  ```sh
  colcon build
  ```
