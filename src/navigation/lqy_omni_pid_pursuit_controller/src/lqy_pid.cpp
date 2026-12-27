// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "lqy_omni_pid_pursuit_controller/lqy_pid.hpp"

#include <algorithm>

double PID::calculate(double error, double dt, double integral_limit)
{
  integral_ = std::clamp(integral_ + error * dt, -integral_limit, integral_limit);
  const double derivative = (error - previous_error_) / dt;
  previous_error_ = error;
  return std::clamp(kp * error + ki * integral_ + kd * derivative, output_min, output_max);
}

void PID::reset()
{
  previous_error_ = 0.;
  integral_ = 0.;
}
