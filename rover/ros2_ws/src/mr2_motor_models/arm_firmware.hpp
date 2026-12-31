// SPDX-License-Identifier: MIT
#pragma once
#include "firmware.hpp"
#include <array>

namespace mr2_rover_gazebo {
using Angles = std::array<double, 7>;
// Order and boot offsets follow 2026/hardware/arm.xacro.
constexpr Angles home{0, 0, -M_PI / 4, 0, 3 * M_PI / 4, 0, 0};
constexpr Angles lower{-3.490658504, -M_PI / 4, -1.745329252, -3.490658504, 0, -M_PI, 0};
constexpr Angles upper{3.490658504, M_PI / 2, 0, 3.490658504, 3.490658504, M_PI, 1.308996939};
constexpr std::array<const char *, 7> armNames{"arm_j1", "arm_j2", "arm_j3",     "arm_j4",
                                               "arm_j5", "arm_j6", "arm_gripper"};

inline double armSpeed(size_t i, double desired, double measured) {
  if (!std::isfinite(desired) || !std::isfinite(measured))
    return 0;
  double limit = i == 6 ? 2. : 1.;
  return std::clamp(35 * (std::clamp(desired, lower[i], upper[i]) - measured), -limit, limit);
}

// Inverse pair for the real CanHW simple transmissions and the shoulder/elbow four-bar.
struct ArmFirmware {
  Angles commands{}, age{1, 1, 1, 1, 1, 1, 1};
  bool armed = false;

  static Angles motors(const Angles &q) {
    return {-2 * q[0], -50 * q[1], 50 * (q[1] + q[2]), q[3], -q[4], -q[5], q[6]};
  }
  void tick(double dt) {
    for (auto &a : age)
      a = dt >= 0 ? a + dt : 1;
  }
  Angles target(const Angles &position) const {
    auto m = commands;
    // A signed AK position sample is limited to 3276.7 degrees from boot.
    // Keep a margin for discretisation at the edge of the feedback range.
    m[1] = std::clamp(m[1], -56., 56.);
    m[2] = std::clamp(m[2], -56., 56.);
    Angles q{-m[0] / 2, -m[1] / 50, home[2] + (m[1] + m[2]) / 50, m[3], home[4] - m[4],
             -m[5],     m[6]};
    for (size_t i = 0; i < 7; ++i)
      if (age[i] > .5)
        q[i] = position[i];
    if (age[1] > .5 || age[2] > .5) {
      q[1] = position[1];
      q[2] = position[2];
    }
    if (!armed)
      q[6] = position[6];
    return q;
  }

  bool receive(const can_frame &f) {
    constexpr unsigned base = CAN_EFF_FLAG | 0x465;
    if (f.can_id >= base && f.can_id < base + 6 && f.can_dlc == 4) {
      unsigned i = f.can_id - base;
      uint32_t raw = 0;
      for (int j = 0; j < 4; ++j)
        raw = (raw << 8) | f.data[j];
      commands[i] = int32_t(raw) * M_PI / 1800000.;
      age[i] = 0;
    } else if (f.can_id == 0x239 && f.can_dlc == 1 && f.data[0] <= 1) {
      armed = f.data[0];
      if (!armed)
        age[6] = 1;
    } else if (f.can_id == 0x209 && f.can_dlc == 4) {
      commands[6] = int32_t(Firmware::read32(f.data)) * M_PI / 180000.;
      age[6] = 0;
    } else
      return false;
    return true;
  }
  can_frame config() const {
    can_frame f{};
    f.can_id = 0x439;
    f.can_dlc = 8;
    Firmware::write32(f.data, 1000);
    f.data[4] = 3;
    f.data[5] = 1;
    f.data[6] = 2;
    return f;
  }
  can_frame diagnostic() const {
    can_frame f{};
    f.can_id = 0x5f9;
    f.can_dlc = 8;
    f.data[0] = 0xfb;
    f.data[1] = f.data[2] = 3;
    f.data[3] = 1;
    f.data[4] = 0x06;
    f.data[7] = armed ? 2 : 0;
    return f;
  }
  can_frame feedback(size_t i, Angles q, const Angles &v) const {
    can_frame f{};
    if (i == 6) {
      f.can_id = 0x409;
      f.can_dlc = 4;
      Firmware::write32(f.data, std::lround(q[6] * 180000 / M_PI));
    } else {
      f.can_id = CAN_EFF_FLAG | (0x2965 + i);
      f.can_dlc = 8;
      for (size_t j = 0; j < 6; ++j)
        q[j] -= home[j];
      auto put = [&](unsigned offset, double value) {
        uint16_t raw = std::lround(std::clamp(value, -32768., 32767.));
        f.data[offset] = raw >> 8;
        f.data[offset + 1] = raw;
      };
      put(0, motors(q)[i] * 1800 / M_PI);
      put(2, motors(v)[i] * 3 / M_PI);
      f.data[6] = 25;
    }
    return f;
  }
};
} // namespace mr2_rover_gazebo
