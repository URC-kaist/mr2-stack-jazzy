// SPDX-License-Identifier: MIT
#pragma once
#include "output_actuator.hpp"

namespace mr2_rover_gazebo {
// Decode the same simulation parameters from either SDF or the expanded xacro.
template <class Value>
OutputActuator output_actuator(Value value, bool steering) {
  double limit = steering ? value("expected_output_max_deg") * M_PI / 180 : 0;
  return {static_cast<unsigned>(value("node_id")), steering,
          value("direction"), limit, value("speed")};
}

template <class Value>
Firmware motor_firmware(Value value, bool steering, bool can, bool has_host) {
  Firmware fw(can ? value("node_id") : 0, steering);
  fw.model.speed = value("speed");
  fw.model.accel = value("acceleration");
  if (steering) {
    fw.model.travel = value("travel");
    fw.model.decel = value("deceleration");
    if (can) {
      fw.zero = value("zero_offset_rad");
      fw.counts = value("position_counts_per_output_turn");
      fw.reduction = value("speed_feedback_reduction");
    }
  } else {
    fw.model.torque_limit = value("torque_limit");
    fw.model.kp = value("kp");
    fw.model.ki = value("ki");
    if (can) {
      fw.direction = value("direction");
      fw.position_range = value("feedback_position_half_range_rad");
      fw.velocity_range = value("feedback_velocity_half_range_rad_s");
      fw.torque_range = value("feedback_torque_half_range_nm");
      fw.period = value("feedback_position_wrap_period_rad");
      if (has_host)
        fw.host = value("host_id");
    }
  }
  return fw;
}
} // namespace mr2_rover_gazebo
