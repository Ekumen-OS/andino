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

# Images of the Andino ROS 2 packages, see README.md. Run it from the root of the repository:
#
#   docker buildx bake -f docker/docker-bake.hcl andino       Production image
#   docker buildx bake -f docker/docker-bake.hcl andino-dev   Development image

variable "USER_UID" {
  description = "UID of the user of the development image, which should be the one of the host."
  default     = "1000"
}

variable "USER_GID" {
  description = "GID of the user of the development image, which should be the one of the host."
  default     = "1000"
}

group "default" {
  targets = ["andino-dev"]
}

target "andino" {
  context    = "."
  dockerfile = "docker/Dockerfile"
  target     = "prod"
  tags       = ["andino:latest"]
}

target "andino-dev" {
  context    = "."
  dockerfile = "docker/Dockerfile"
  target     = "dev"
  tags       = ["andino-dev:latest"]
  args = {
    USER_UID = USER_UID
    USER_GID = USER_GID
  }
}
