// BSD 3-Clause License
//
// Copyright (c) 2026, Ekumen Inc.
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice, this
//    list of conditions and the following disclaimer.
//
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
//
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from
//    this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
// DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
// FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
// DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
// SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
// OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
// OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#include "andino/bsp/arduino/imu_arduino.h"

#include "andino/bsp/arduino/arduino_core.h"

// The vendor headers (Wire and the Adafruit library) are included with the warnings that the strict
// flags of this project would turn into errors silenced, like the Arduino core.
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wuseless-cast"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif
#include <Adafruit_BNO055.h>
#include <Wire.h>
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

/// Adafruit BNO055 IMU sensor instance.
static Adafruit_BNO055 g_bno055_imu(55, BNO055_ADDRESS_A, &Wire);

namespace andino {

bool ImuArduino::begin() const {
  if (!g_bno055_imu.begin()) {
    return false;
  }
  g_bno055_imu.setExtCrystalUse(true);
  return true;
}

Imu::Orientation ImuArduino::get_orientation() const {
  // See https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/overview for
  // further information.
  imu::Quaternion orientation = g_bno055_imu.getQuat();
  return Orientation{orientation.x(), orientation.y(), orientation.z(), orientation.w()};
}

Imu::Vector3 ImuArduino::get_angular_velocity() const {
  // See https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/overview for
  // further information.
  imu::Vector<3> angular_velocity = g_bno055_imu.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  // The Adafruit library returns the angular velocity in degrees per second.
  return Vector3{angular_velocity.x() * DEG_TO_RAD, angular_velocity.y() * DEG_TO_RAD,
                 angular_velocity.z() * DEG_TO_RAD};
}

Imu::Vector3 ImuArduino::get_linear_acceleration() const {
  // See https://learn.adafruit.com/adafruit-bno055-absolute-orientation-sensor/overview for
  // further information.
  imu::Vector<3> linear_acceleration = g_bno055_imu.getVector(Adafruit_BNO055::VECTOR_LINEARACCEL);
  return Vector3{linear_acceleration.x(), linear_acceleration.y(), linear_acceleration.z()};
}

}  // namespace andino
