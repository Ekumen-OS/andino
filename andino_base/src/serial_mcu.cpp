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
#include "andino_base/serial_mcu.h"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

namespace andino_base {

namespace {

// Converts a baud rate to its LibSerial value. It returns BAUD_INVALID if it isn't supported.
LibSerial::BaudRate to_libserial_baud_rate(int32_t baud_rate) {
  switch (baud_rate) {
    case 9600:
      return LibSerial::BaudRate::BAUD_9600;
    case 19200:
      return LibSerial::BaudRate::BAUD_19200;
    case 38400:
      return LibSerial::BaudRate::BAUD_38400;
    case 57600:
      return LibSerial::BaudRate::BAUD_57600;
    case 115200:
      return LibSerial::BaudRate::BAUD_115200;
    default:
      return LibSerial::BaudRate::BAUD_INVALID;
  }
}

}  // namespace

std::unique_ptr<SerialMcu> SerialMcu::open(const std::string& serial_device, int32_t baud_rate, int32_t timeout_ms) {
  const LibSerial::BaudRate libserial_baud_rate = to_libserial_baud_rate(baud_rate);
  if (libserial_baud_rate == LibSerial::BaudRate::BAUD_INVALID) {
    std::cerr << "Unsupported baud rate: " << baud_rate << "." << std::endl;
    return nullptr;
  }

  // The constructor is private, so std::make_unique cannot be used.
  std::unique_ptr<SerialMcu> serial_mcu(new SerialMcu());
  serial_mcu->timeout_ms_ = timeout_ms;
  LibSerial::SerialPort& serial_port = serial_mcu->serial_port_;
  try {
    serial_port.Open(serial_device);

    std::cout << "Waiting 2 seconds for the Microcontroller to be ready..." << std::endl;
    // When the Microcontroller is reset, it takes a few seconds to be ready.
    // And tipically when the serial port is opened, the Microcontroller is reset.
    std::this_thread::sleep_for(std::chrono::seconds(2));

    // Configure the serial port.
    serial_port.SetBaudRate(libserial_baud_rate);
    serial_port.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
    serial_port.SetParity(LibSerial::Parity::PARITY_NONE);
    serial_port.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
    serial_port.SetFlowControl(LibSerial::FlowControl::FLOW_CONTROL_NONE);
    serial_port.SetDTR(false);
    serial_port.SetRTS(false);
    // Flush buffers.
    serial_port.FlushIOBuffers();
  } catch (const std::exception& e) {
    std::cerr << "Failed to open serial device " << serial_device << ": " << e.what() << std::endl;
    return nullptr;
  }
  return serial_mcu;
}

bool SerialMcu::is_connected() const { return serial_port_.IsOpen(); }

void SerialMcu::reset_encoders() { send_message("rstenc"); }

SerialMcu::EncodersData SerialMcu::read_encoders() {
  static const std::string delimiter = " ";

  const std::string response = send_message("getenc");
  const size_t del_pos = response.find(delimiter);
  const std::string token_1 = response.substr(0, del_pos).c_str();
  const std::string token_2 = response.substr(del_pos + delimiter.length()).c_str();
  return {std::atoi(token_1.c_str()), std::atoi(token_2.c_str())};
}

bool SerialMcu::is_imu_available() { return std::atoi(send_message("hasimu").c_str()) != 0; }

SerialMcu::EncodersAndImuData SerialMcu::read_encoders_and_imu() {
  static const std::string delimiter = " ";

  const std::string response = send_message("getencimu");

  std::istringstream iss(response);
  EncodersAndImuData encoders_and_imu_data;
  iss >> encoders_and_imu_data.encoders_data[0] >> encoders_and_imu_data.encoders_data[1];
  iss >> encoders_and_imu_data.imu_data.orientation[0] >> encoders_and_imu_data.imu_data.orientation[1] >>
      encoders_and_imu_data.imu_data.orientation[2] >> encoders_and_imu_data.imu_data.orientation[3];
  iss >> encoders_and_imu_data.imu_data.angular_velocity[0] >> encoders_and_imu_data.imu_data.angular_velocity[1] >>
      encoders_and_imu_data.imu_data.angular_velocity[2];
  iss >> encoders_and_imu_data.imu_data.linear_acceleration[0] >>
      encoders_and_imu_data.imu_data.linear_acceleration[1] >> encoders_and_imu_data.imu_data.linear_acceleration[2];
  return encoders_and_imu_data;
}

void SerialMcu::set_motors_speed(int left_motor_speed, int right_motor_speed) {
  std::stringstream ss;
  ss << "setspd " << left_motor_speed << " " << right_motor_speed;
  send_message(ss.str());
}

void SerialMcu::set_motors_pwm(int left_motor_pwm, int right_motor_pwm) {
  std::stringstream ss;
  ss << "setpwm " << left_motor_pwm << " " << right_motor_pwm;
  send_message(ss.str());
}

void SerialMcu::set_pid_tuning_gains(float kp, float kd, float ki, float ko) {
  std::stringstream ss;
  ss << "setpid " << kp << " " << kd << " " << ki << " " << ko;
  send_message(ss.str());
}

std::string SerialMcu::send_message(const std::string& msg) {
  // Add carriage return to the message.
  const std::string msg_to_send = msg + '\r';
  // Send the message.
  serial_port_.Write(msg_to_send);

  // Get response from the microcontroller.
  std::string response;
  try {
    serial_port_.ReadLine(response, '\n', timeout_ms_);
  } catch (LibSerial::ReadTimeout&) {
    std::cerr << "Response to " << msg << " timed out." << std::endl;
  }
  // Error responses have the form "[ERROR] <description>". Report them and return no data.
  if (response.rfind("[ERROR]", 0) == 0) {
    std::cerr << "Command " << msg << " failed: " << response;
    return "";
  }
  return response;
}

}  // namespace andino_base
