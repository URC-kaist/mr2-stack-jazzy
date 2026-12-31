// SPDX-License-Identifier: MIT
#pragma once

#include "firmware.hpp"
#include <unistd.h>

namespace mr2_rover_gazebo {
// 2026 NoFW: fixed As5600 and VelocityOnly profiles. Status comes from the
// simulated joint, never from the last command. All wire units are millidegrees.
struct OutputActuator {
  unsigned id;
  bool steering;
  double direction, limit, speed;
  bool armed = false;
  double target = 0, age = 1;

  void receive(const can_frame &f) {
    if (f.can_id == 0x230 + id && f.can_dlc == 1 && f.data[0] <= 1) {
      armed = f.data[0];
      if (!armed)
        age = 1;
    } else if (f.can_id == (steering ? 0x200 : 0x210) + id && f.can_dlc == 4) {
      target = direction * int32_t(Firmware::read32(f.data)) * M_PI / 180000.;
      age = 0;
    }
  }

  // No measured motor dynamics for this chassis. Model the on-board
  // velocity servo and bound the steering response at the URDF limit.
  double step(double dt, double position) {
    age = dt >= 0 ? age + dt : 1;
    if (!armed || age > .5)
      return 0;
    auto desired = steering ? 50 * (std::clamp(target, -limit, limit) - position) : target;
    return std::clamp(desired, -speed, speed);
  }

  template <class Send>
  void feedback(double position, double velocity, Send send) const {
    can_frame f{};
    f.can_id = (steering ? 0x400 : 0x410) + id;
    f.can_dlc = 4;
    Firmware::write32(f.data, std::lround(direction * (steering ? position : velocity) *
                                         180000 / M_PI));
    send(f);
    if (steering) {
      const auto mdeg = std::lround(limit * 180000 / M_PI);
      f.can_id = 0x420 + id;
      f.can_dlc = 8;
      Firmware::write32(f.data, -mdeg);
      Firmware::write32(f.data + 4, mdeg);
      send(f);
    }
    f = {};
    f.can_id = 0x430 + id;
    f.can_dlc = 8;
    Firmware::write32(f.data, 1000);
    f.data[4] = steering ? 1 : 0;
    f.data[5] = steering ? 1 : 2;
    f.data[6] = steering ? 2 : 1;
    send(f);
    f = {};
    f.can_id = 0x5f0 + id;
    f.can_dlc = 8;
    f.data[0] = 0xfb;
    f.data[1] = f.data[2] = steering ? 1 : 0;
    f.data[3] = steering ? 1 : 2;
    f.data[4] = steering ? 0x0e : 0x05;
    f.data[7] = (steering ? 1 : 0) | (armed ? 2 : 0);
    send(f);
  }
};
} // namespace mr2_rover_gazebo
