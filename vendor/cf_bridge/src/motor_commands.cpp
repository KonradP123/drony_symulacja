// Copyright 2026 Hubert Szolc, EPAS Group, AGH University of Krakow

// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:

// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.

// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "cf_bridge/motor_commands.hpp"

#include <algorithm>

#include "uav_utils/rotor_allocation.hpp"

namespace epas::crazyflie
{

std::optional<MotorCommand> motor_command_from_thrusts(const Eigen::Vector4d & normalised_thrusts)
{
  if (!normalised_thrusts.allFinite()) {
    return std::nullopt;
  }
  // Stack rotor i -> Crazyflie motor: M1 = 1 front-right, M2 = 4 rear-right,
  // M3 = 2 rear-left, M4 = 3 front-left
  constexpr std::array<int, 4> kStackRotorOfMotor = {0, 3, 1, 2};
  MotorCommand command;
  for (std::size_t motor = 0; motor < command.size(); ++motor) {
    command[motor] = std::clamp(normalised_thrusts(kStackRotorOfMotor[motor]), 0.0, 1.0);
  }
  return command;
}

std::optional<MotorCommand> motor_command_from_wrench(
  const VehicleParams & vehicle, const Eigen::Vector4d & wrench)
{
  return motor_command_from_thrusts(
    rotor_thrusts_from_wrench(vehicle, wrench) / vehicle.max_rotor_thrust());
}

}  // namespace epas::crazyflie
