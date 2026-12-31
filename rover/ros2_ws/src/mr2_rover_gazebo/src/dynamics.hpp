// SPDX-License-Identifier: MIT
#pragma once
#include <cmath>
#include <algorithm>

namespace mr2_rover_gazebo {
struct Dynamics {
  double speed = 0, travel = 0, accel = 0, decel = 0;
  double kp = 0, ki = 0, torque_limit = 0;
  double reference = 0, integral = 0, torque = 0;

  double steer(double target, double angle, double dt) {
    const double error = std::clamp(target, -travel, travel) - angle;
    // Approach the target on the braking curve, allowing for one sample.
    const double dv = decel * dt;
    const double brake = std::sqrt(dv * dv + 2 * decel * std::abs(error)) - dv;
    const double desired = std::copysign(std::min(speed, brake), error);
    const double rate = reference * (desired - reference) < 0 ? decel : accel;
    reference += std::clamp(desired - reference, -rate * dt, rate * dt);
    return reference;
  }

  double drive(double target, double measured, double dt) {
    target = std::clamp(target, -speed, speed);
    reference += std::clamp(target - reference, -accel * dt, accel * dt);
    const double error = reference - measured;
    const double candidate = integral + ki * dt * error;
    // Conditional integration prevents windup on prolonged climbs.
    const double raw = kp * error + candidate;
    if (std::abs(raw) <= torque_limit || error * raw < 0) {
      integral = std::clamp(candidate, -torque_limit, torque_limit);
    }
    torque = std::clamp(kp * error + integral, -torque_limit, torque_limit);
    return torque;
  }
};

} // namespace mr2_rover_gazebo
