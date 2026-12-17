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
#include "cf_bridge/rate_commands.hpp"

#include <algorithm>
#include <cmath>

namespace epas::crazyflie
{

namespace
{
constexpr double kMaxCommand = 65535.0;
constexpr double kDegreesPerRadian = 180.0 / M_PI;
}  // namespace

std::array<float, 4> RateCommand::to_array() const
{
  return {roll_rate, pitch_rate, yaw_rate, thrust};
}

std::optional<RateCommand> rate_command_from_thrust_and_rates(
  double collective_thrust, const Eigen::Vector3d & body_rates, double mass, double gravity,
  const RateSettings & settings)
{
  if (!std::isfinite(collective_thrust) || !body_rates.allFinite()) {
    return std::nullopt;
  }
  const double thrust = std::max(collective_thrust, settings.min_thrust_to_weight * mass * gravity);
  const double word =
    std::clamp(thrust / 4.0 / settings.thrust_max * kMaxCommand, 0.0, kMaxCommand);
  const Eigen::Vector3d degrees = body_rates * kDegreesPerRadian;
  return RateCommand{
    static_cast<float>(degrees.x()), static_cast<float>(-degrees.y()),
    static_cast<float>(degrees.z()), static_cast<float>(std::round(word))};
}

}  // namespace epas::crazyflie
