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

#ifndef LQY_OMNI_PID_PURSUIT_CONTROLLER__LQY_PID_HPP_
#define LQY_OMNI_PID_PURSUIT_CONTROLLER__LQY_PID_HPP_

class PID
{
public:
  double kp{}, ki{}, kd{};
  double output_min{}, output_max{};

  double calculate(double error, double dt, double integral_limit);
  void reset();

private:
  double previous_error_{};
  double integral_{};
};

#endif  // LQY_OMNI_PID_PURSUIT_CONTROLLER__LQY_PID_HPP_
