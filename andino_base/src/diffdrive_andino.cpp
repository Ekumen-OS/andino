// BSD 3-Clause License
//
// Copyright (c) 2023, Ekumen Inc.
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
#include "andino_base/diffdrive_andino.h"

#include <limits>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

#include "andino_base/serial_mcu.h"

namespace andino_base {

namespace {

// Creates a SerialMcu connected to the configured serial device.
std::unique_ptr<Mcu> make_serial_mcu(const DiffDriveAndino::Config& config) {
  return SerialMcu::open(config.serial_device, config.baud_rate, config.timeout);
}

// Returns the names of the state interfaces of an IMU, which are the ones that the
// imu_sensor_broadcaster expects, along with the values of @p imu_data they correspond to.
std::vector<std::pair<std::string, double*>> get_imu_interfaces(Mcu::ImuData* imu_data) {
  return {
      {"orientation.x", &imu_data->orientation[0]},
      {"orientation.y", &imu_data->orientation[1]},
      {"orientation.z", &imu_data->orientation[2]},
      {"orientation.w", &imu_data->orientation[3]},
      {"angular_velocity.x", &imu_data->angular_velocity[0]},
      {"angular_velocity.y", &imu_data->angular_velocity[1]},
      {"angular_velocity.z", &imu_data->angular_velocity[2]},
      {"linear_acceleration.x", &imu_data->linear_acceleration[0]},
      {"linear_acceleration.y", &imu_data->linear_acceleration[1]},
      {"linear_acceleration.z", &imu_data->linear_acceleration[2]},
  };
}

// Checks that the state interfaces of the sensor are exactly the ones of an IMU, in any order.
bool has_imu_state_interfaces(const hardware_interface::ComponentInfo& sensor) {
  std::set<std::string> expected;
  Mcu::ImuData imu_data;
  for (const auto& [name, value] : get_imu_interfaces(&imu_data)) {
    expected.insert(name);
  }
  std::set<std::string> actual;
  for (const hardware_interface::InterfaceInfo& interface : sensor.state_interfaces) {
    actual.insert(interface.name);
  }
  return actual == expected && sensor.state_interfaces.size() == expected.size();
}

}  // namespace

DiffDriveAndino::DiffDriveAndino() : DiffDriveAndino(make_serial_mcu) {}

DiffDriveAndino::DiffDriveAndino(McuFactory mcu_factory) : mcu_factory_(std::move(mcu_factory)) {}

hardware_interface::CallbackReturn DiffDriveAndino::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "On init...");

  config_.left_wheel_name = info_.hardware_parameters[kLeftWheelNameParam];
  RCLCPP_DEBUG(logger_, (kLeftWheelNameParam + static_cast<std::string>(": ") + config_.left_wheel_name).c_str());
  config_.right_wheel_name = info_.hardware_parameters[kRightWheelNameParam];
  RCLCPP_DEBUG(logger_, (kRightWheelNameParam + static_cast<std::string>(": ") + config_.right_wheel_name).c_str());
  config_.serial_device = info_.hardware_parameters[kSerialDeviceParam];
  RCLCPP_DEBUG(logger_, (kSerialDeviceParam + static_cast<std::string>(": ") + config_.serial_device).c_str());
  config_.baud_rate = std::stoi(info_.hardware_parameters[kBaudRateParam]);
  RCLCPP_DEBUG(logger_,
               (kBaudRateParam + static_cast<std::string>(": ") + info_.hardware_parameters[kBaudRateParam]).c_str());
  config_.timeout = std::stoi(info_.hardware_parameters[kTimeoutParam]);
  RCLCPP_DEBUG(logger_,
               (kTimeoutParam + static_cast<std::string>(": ") + info_.hardware_parameters[kTimeoutParam]).c_str());
  config_.enc_ticks_per_rev = std::stoi(info_.hardware_parameters[kEncTicksPerRevParam]);
  RCLCPP_DEBUG(logger_,
               (kEncTicksPerRevParam + static_cast<std::string>(": ") + info_.hardware_parameters[kEncTicksPerRevParam])
                   .c_str());

  for (const hardware_interface::ComponentInfo& joint : info.joints) {
    // DiffDriveAndino has exactly two states and one command interface on each joint
    if (joint.command_interfaces.size() != 1) {
      RCLCPP_FATAL(logger_, "Joint '%s' has %zu command interfaces found. 1 expected.", joint.name.c_str(),
                   joint.command_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
    if (joint.state_interfaces.size() != 2) {
      RCLCPP_FATAL(logger_, "Joint '%s' has %zu state interfaces found. 1 expected.", joint.name.c_str(),
                   joint.state_interfaces.size());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  // The IMU is optional: it is only used if the robot description has a sensor.
  config_.imu_sensor_name.clear();
  if (info.sensors.size() > 1) {
    RCLCPP_FATAL(logger_, "%zu sensors found. At most 1 (the IMU) expected.", info.sensors.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!info.sensors.empty()) {
    const hardware_interface::ComponentInfo& sensor = info.sensors.front();
    if (!has_imu_state_interfaces(sensor)) {
      RCLCPP_FATAL(logger_, "Sensor '%s' doesn't have the state interfaces of an IMU.", sensor.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    config_.imu_sensor_name = sensor.name;
  }
  // There is no IMU data until the first read.
  for (const auto& [name, value] : get_imu_interfaces(&imu_data_)) {
    *value = std::numeric_limits<double>::quiet_NaN();
  }

  // Set up the wheels
  left_wheel_.Setup(config_.left_wheel_name, config_.enc_ticks_per_rev);
  right_wheel_.Setup(config_.right_wheel_name, config_.enc_ticks_per_rev);

  RCLCPP_INFO(logger_, "Finished On init.");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAndino::on_configure(const rclcpp_lifecycle::State& /*previous_state*/) {
  RCLCPP_INFO(logger_, "On configure...");

  // Set up communication with the microcontroller.
  mcu_ = mcu_factory_(config_);
  if (!mcu_) {
    RCLCPP_FATAL(logger_, "Failed to set up the communication with the microcontroller.");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (has_imu() && !mcu_->is_imu_available()) {
    RCLCPP_FATAL(logger_,
                 "The robot description has an IMU, but the microcontroller didn't detect it. Check its wiring, or "
                 "remove it from the robot description.");
    mcu_.reset();
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(logger_, "Finished Configuration");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAndino::on_cleanup(const rclcpp_lifecycle::State& /* previous_state */) {
  RCLCPP_INFO(logger_, "On cleanup...");

  // Close the communication with the microcontroller.
  mcu_.reset();

  RCLCPP_INFO(logger_, "Finished Cleanup");

  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> DiffDriveAndino::export_state_interfaces() {
  // We need to set up a position and a velocity interface for each wheel
  std::vector<hardware_interface::StateInterface> state_interfaces;

  // TODO(francocipollone): Probably we could use the information obtained via info_ variable about the joint name
  // directly.
  state_interfaces.emplace_back(
      hardware_interface::StateInterface(left_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &left_wheel_.vel_));
  state_interfaces.emplace_back(
      hardware_interface::StateInterface(left_wheel_.name_, hardware_interface::HW_IF_POSITION, &left_wheel_.pos_));
  state_interfaces.emplace_back(
      hardware_interface::StateInterface(right_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &right_wheel_.vel_));
  state_interfaces.emplace_back(
      hardware_interface::StateInterface(right_wheel_.name_, hardware_interface::HW_IF_POSITION, &right_wheel_.pos_));

  if (has_imu()) {
    for (const auto& [name, value] : get_imu_interfaces(&imu_data_)) {
      state_interfaces.emplace_back(hardware_interface::StateInterface(config_.imu_sensor_name, name, value));
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DiffDriveAndino::export_command_interfaces() {
  // We need to set up a velocity command interface for each wheel

  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(
      hardware_interface::CommandInterface(left_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &left_wheel_.cmd_));
  command_interfaces.emplace_back(
      hardware_interface::CommandInterface(right_wheel_.name_, hardware_interface::HW_IF_VELOCITY, &right_wheel_.cmd_));

  return command_interfaces;
}

hardware_interface::CallbackReturn DiffDriveAndino::on_activate(const rclcpp_lifecycle::State& /* previous_state */) {
  RCLCPP_INFO(logger_, "On activate...");
  RCLCPP_INFO(logger_, "Finished Activation");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn DiffDriveAndino::on_deactivate(const rclcpp_lifecycle::State& /* previous_state */) {
  RCLCPP_INFO(logger_, "On deactivate...");
  RCLCPP_INFO(logger_, "Finished Deactivation");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type DiffDriveAndino::read(const rclcpp::Time& /* time */, const rclcpp::Duration& period) {
  const double delta_secs = period.seconds();

  if (!mcu_->is_connected()) {
    RCLCPP_ERROR(logger_, "MCU is not connected.");
    return hardware_interface::return_type::ERROR;
  }

  Mcu::EncodersData encoders;
  if (has_imu()) {
    // Read everything with a single command, to save a round trip to the microcontroller.
    const Mcu::EncodersAndImuData data = mcu_->read_encoders_and_imu();
    encoders = data.encoders_data;
    imu_data_ = data.imu_data;
  } else {
    encoders = mcu_->read_encoders();
  }

  left_wheel_.enc_ = encoders[0];
  right_wheel_.enc_ = encoders[1];

  const double left_pos_prev = left_wheel_.pos_;
  left_wheel_.pos_ = left_wheel_.Angle();
  left_wheel_.vel_ = (left_wheel_.pos_ - left_pos_prev) / delta_secs;

  const double right_pos_prev = right_wheel_.pos_;
  right_wheel_.pos_ = right_wheel_.Angle();
  right_wheel_.vel_ = (right_wheel_.pos_ - right_pos_prev) / delta_secs;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type DiffDriveAndino::write(const rclcpp::Time& /* time */,
                                                       const rclcpp::Duration& /* period */) {
  if (!mcu_->is_connected()) {
    RCLCPP_ERROR(logger_, "MCU is not connected.");
    return hardware_interface::return_type::ERROR;
  }

  // The command is in rad/sec (rps), we need to convert it to ticks/sec (tps)
  // Using the rads per tick(rpt) of the motor information
  // Formula: ticks/sec = rads/sec / rads/tick

  const int left_value_target = static_cast<int>(left_wheel_.cmd_ / left_wheel_.rads_per_tick_);
  const int right_value_target = static_cast<int>(right_wheel_.cmd_ / right_wheel_.rads_per_tick_);
  mcu_->set_motors_speed(left_value_target, right_value_target);

  return hardware_interface::return_type::OK;
}

}  // namespace andino_base

PLUGINLIB_EXPORT_CLASS(andino_base::DiffDriveAndino, hardware_interface::SystemInterface)
