# syntax=docker/dockerfile:1

# BSD 3-Clause License
#
# Copyright (c) 2026, Ekumen Inc.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

# Images of the Andino ROS 2 packages. They are defined in docker-bake.hcl, see docker/README.md.
#
#   base ─┬─ dependencies (only resolves the names of the packages to install)
#         └─ runtime-base ─┬─ runtime (+ the packages built in builder)
#                          └─ toolchain ─┬─ builder
#                                        ├─ test
#                                        └─ dev

ARG ROS_DISTRO=jazzy

# Common to all the images: ROS, the user and the entrypoint.
FROM ros:${ROS_DISTRO}-ros-core AS base
SHELL ["/bin/bash", "-e", "-o", "pipefail", "-c"]
# The Ubuntu 24.04 image already has a user with the UID 1000, which is replaced.
# The groups give access to the serial ports and the camera.
RUN if id ubuntu &> /dev/null; then userdel --remove ubuntu; fi; \
    useradd --uid 1000 --user-group --create-home --shell /bin/bash \
        --groups dialout,plugdev,video andino; \
    install -d -o andino -g andino /home/andino/ws
COPY --chmod=755 docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
WORKDIR /home/andino/ws
CMD ["bash"]

# Resolves the dependencies declared in the package.xml files to apt packages. Only the resulting
# lists are copied to the other stages, so they are reinstalled only when a dependency changes.
FROM base AS dependencies
RUN apt-get update; \
    apt-get install -y --no-install-recommends python3-rosdep; \
    rosdep init; \
    rosdep update --rosdistro "${ROS_DISTRO}"
COPY --parents andino_*/package.xml /manifests/
RUN resolve() { \
        rosdep keys --from-paths /manifests --ignore-src --rosdistro "${ROS_DISTRO}" "$@" \
            | xargs rosdep resolve --rosdistro "${ROS_DISTRO}" | grep -v '^#' | tr ' ' '\n' | sort -u; \
    }; \
    mkdir /dependencies; \
    resolve -t exec > /dependencies/runtime.txt; \
    resolve -t buildtool -t buildtool_export -t build -t build_export -t test > /dependencies/build.txt

# The runtime dependencies of the packages.
FROM base AS runtime-base
COPY --from=dependencies /dependencies/runtime.txt /tmp/
RUN apt-get update; \
    xargs apt-get install -y --no-install-recommends < /tmp/runtime.txt; \
    rm -rf /var/lib/apt/lists/* /tmp/runtime.txt

# Adds what is needed to build and test the packages.
FROM runtime-base AS toolchain
COPY --from=dependencies /dependencies/build.txt /tmp/
RUN apt-get update; \
    xargs apt-get install -y --no-install-recommends \
        build-essential python3-colcon-common-extensions < /tmp/build.txt; \
    rm -rf /var/lib/apt/lists/* /tmp/build.txt

# Builds the packages that the runtime image installs.
FROM toolchain AS builder
COPY --parents andino_* src/
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash"; \
    colcon build --merge-install --install-base /opt/andino --cmake-args -DBUILD_TESTING=OFF

# Runs the tests of the packages.
FROM toolchain AS test
USER andino
COPY --chown=andino:andino --parents andino_* src/
RUN source "/opt/ros/${ROS_DISTRO}/setup.bash"; colcon build
CMD ["colcon", "test", "--event-handlers", "console_direct+", "--return-code-on-test-failure"]

# Development environment. It doesn't contain the packages: the repository is mounted in the
# workspace, so the user has the UID and GID of the host to be able to edit the files.
FROM toolchain AS dev
ARG USER_UID=1000
ARG USER_GID=1000
COPY docker/dev-requirements.txt /tmp/
RUN apt-get update; \
    xargs apt-get install -y --no-install-recommends < /tmp/dev-requirements.txt; \
    rm /tmp/dev-requirements.txt; \
    groupmod --non-unique --gid "${USER_GID}" andino; \
    usermod --non-unique --uid "${USER_UID}" --append --groups sudo andino; \
    chown -R andino:andino /home/andino; \
    echo 'andino ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/andino; \
    rosdep init
USER andino
RUN rosdep update --rosdistro "${ROS_DISTRO}"; \
    mkdir src; \
    { \
        echo 'source "/opt/ros/${ROS_DISTRO}/setup.bash"'; \
        echo 'if [ -f ~/ws/install/setup.bash ]; then source ~/ws/install/setup.bash; fi'; \
        echo 'source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash'; \
    } >> ~/.bashrc

# Runs the robot.
FROM runtime-base AS runtime
COPY --from=builder /opt/andino /opt/andino
USER andino
