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

# Images of the Andino ROS 2 packages, see docker/README.md.
#
#   docker buildx bake dev          Development image for the default distro
#   docker buildx bake dev-humble   The same one for another distro
#   docker buildx bake all          All the images for all the distros

variable "IMAGE" {
  description = "Name of the images, without the tag."
  default     = "andino"
}

variable "USER_UID" {
  description = "UID of the user of the development image, which should be the one of the host."
  default     = "1000"
}

variable "USER_GID" {
  description = "GID of the user of the development image, which should be the one of the host."
  default     = "1000"
}

group "default" {
  targets = ["dev"]
}

# The images for the default distro.
group "runtime" {
  targets = ["runtime-jazzy"]
}

group "test" {
  targets = ["test-jazzy"]
}

group "dev" {
  targets = ["dev-jazzy"]
}

# To add or remove a distro, edit the list below.
target "all" {
  name = "${image}-${distro}"
  matrix = {
    image  = ["runtime", "test", "dev"]
    distro = ["jazzy", "humble"]
  }
  context    = "."
  dockerfile = "docker/Dockerfile"
  target     = image
  tags       = ["${IMAGE}:${image}-${distro}"]
  args = merge(
    { ROS_DISTRO = distro },
    image == "dev" ? { USER_UID = USER_UID, USER_GID = USER_GID } : {}
  )
}
