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
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include <gflags/gflags.h>

#include "andino_base/serial_mcu.h"

DEFINE_string(serial_port, "/dev/ttyUSB0", "Serial port");
DEFINE_int32(baud_rate, 115200, "Baud rate");
DEFINE_int32(timeout_ms, 1000, "Timeout in milliseconds for receiving a response from the Microcontroller");

DEFINE_string(msg, "e", "MCU message(default read encoders)");

namespace andino_base {
namespace applications {

// Returns a string with the usage message.
std::string GetUsageMessage() {
  std::stringstream ss;
  ss << "CLI for easy test of the SerialMcu class" << std::endl << std::endl;
  ss << "  serial_mcu_demo --serial_port=/dev/ttyUSB0 --msg='e' " << std::endl << std::endl;
  ss << "  serial_mcu_demo --msg='setpwm 255 255' " << std::endl << std::endl;
  return ss.str();
}

int Main(int argc, char* argv[]) {
  gflags::SetUsageMessage(GetUsageMessage());
  gflags::ParseCommandLineFlags(&argc, &argv, true);

  const std::unique_ptr<SerialMcu> serial_mcu = SerialMcu::open(FLAGS_serial_port, FLAGS_baud_rate, FLAGS_timeout_ms);
  if (!serial_mcu) {
    std::cerr << "Failed to open the serial connection to the Microcontroller." << std::endl;
    return 1;
  }

  std::cout << "MCU is connected: " << (serial_mcu->is_connected() ? "True" : "False") << std::endl;

  // Send message
  // TODO(jballoffet): Change to use public API.
  // std::cout << "Sending message: " << FLAGS_msg << std::endl;
  // const std::string response = serial_mcu.SendMsg(FLAGS_msg);
  // std::cout << "Response: " << response << std::endl;
  return 0;
}

}  // namespace applications
}  // namespace andino_base

int main(int argc, char* argv[]) { return andino_base::applications::Main(argc, argv); }
