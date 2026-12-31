// SPDX-License-Identifier: MIT
#pragma once
#include "dynamics.hpp"
#include <linux/can.h>
#include <cstring>
#include <cstdint>
#include <optional>

namespace mr2_rover_gazebo {
// Only the commands used by GIM6010Device and RS06Device. Values entering
// and leaving the physics engine are always in joint coordinates.
struct Firmware {
  unsigned id;
  bool steering;
  Dynamics model;
  double zero = 0, counts = 0, reduction = 1;
  double direction = 1, position_range = 0, velocity_range = 0, torque_range = 0, period = 0;
  double target = 0, position = 0, velocity = 0, age = 0;
  bool enabled = false;
  unsigned host = 253;
  uint8_t mode = 0;

  Firmware(unsigned node, bool steer) : id(node), steering(steer) {}

  double step(double dt) {
    age += dt;
    if (!enabled || dt < 0) {
      model.reference = model.integral = model.torque = 0;
      return 0;
    }
    if (steering)
      return model.steer(target, position, dt);
    if (age > 0.5)
      target = 0;
    return model.drive(target, velocity, dt);
  }

  static uint32_t read32(const uint8_t *p) {
    return p[0] | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
  }
  static void write32(uint8_t *p, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i)
      p[i] = value >> (8 * i);
  }

  std::optional<can_frame> exchange(const can_frame &in) {
    if (in.can_id & (CAN_RTR_FLAG | CAN_ERR_FLAG))
      return {};
    if (!steering)
      return drive(in);
    if (in.can_id != (0x100 | id) || !in.can_dlc)
      return {};
    can_frame out{};
    out.can_id = id;
    const auto op = out.data[0] = in.data[0];
    constexpr double turn = 2 * M_PI;
    if (op == 0xd0 || op == 0xd1) {
      auto &rate = op == 0xd0 ? model.accel : model.decel;
      if (in.can_dlc == 5) {
        auto raw = read32(in.data + 1);
        if (!raw)
          return {};
        rate = raw * turn / 6000;
      } else if (in.can_dlc != 1)
        return {};
      out.can_dlc = 5;
      write32(out.data + 1, std::llround(rate * 6000 / turn));
    } else if (op == 0xda || op == 0xa3) {
      if (op == 0xda) {
        if (in.can_dlc != 6 || in.data[1])
          return {};
        target = int32_t(read32(in.data + 2)) * turn / counts - zero;
        enabled = true;
      } else if (in.can_dlc != 1)
        return {};
      out.can_dlc = 7;
      write32(out.data + 3, std::llround((position + zero) * counts / turn));
    } else if (op == 0xa2 && in.can_dlc == 1) {
      out.can_dlc = 5;
      write32(out.data + 1, std::llround(velocity * reduction * 6000 / turn));
    } else if ((op == 0xae || op == 0xcf) && in.can_dlc == 1) {
      if (op == 0xcf)
        enabled = false;
      out.can_dlc = 8;
      out.data[5] = 25; // fixed temperature, no thermal model
      out.data[6] = enabled ? 6 : 0;
    } else
      return {};
    return out;
  }

  std::optional<can_frame> drive(const can_frame &in);
};

inline std::optional<can_frame> Firmware::drive(const can_frame &in) {
  if (in.can_dlc != 8 || (in.can_id & 0xe0ffffffu) != (CAN_EFF_FLAG | host << 8 | id))
    return {};
  can_frame out{};
  out.can_dlc = 8;
  out.can_id = CAN_EFF_FLAG | id << 8 | host;
  const auto type = (in.can_id >> 24) & 31;
  if (type == 4) {
    enabled = false;
    target = 0;
  } else if (type == 3) {
    if (mode != 2)
      return {};
    enabled = true;
  } else if (type == 17 || type == 18) {
    if (in.data[2] || in.data[3] || in.data[1] != 0x70)
      return {};
    if (in.data[0] == 5) {
      if (type == 18) {
        if (enabled || in.data[4] != 2)
          return {};
        mode = 2;
        return {}; // host reads mode separately
      }
      out.can_id |= 17u << 24;
      out.data[0] = 5;
      out.data[1] = 0x70;
      out.data[4] = mode;
      return out;
    }
    if (type != 18 || in.data[0] != 10 || mode != 2)
      return {};
    auto bits = read32(in.data + 4);
    float speed;
    static_assert(sizeof(speed) == sizeof(bits));
    std::memcpy(&speed, &bits, sizeof(speed));
    if (!std::isfinite(speed) || std::abs(speed) > 50 || (!enabled && speed != 0))
      return {};
    target = speed * direction;
    age = 0;
  } else
    return {};

  out.can_id |= (2u << 24) | (enabled ? 2u << 22 : 0u);
  auto encode = [&](int offset, double value, double range) {
    const auto unit = std::clamp(value * direction / range, -1., 1.);
    const auto raw = std::lround((unit + 1) * 32767.5);
    out.data[offset] = raw >> 8;
    out.data[offset + 1] = raw & 255;
  };
  encode(0, std::remainder(position, period), position_range);
  encode(2, velocity, velocity_range);
  encode(4, model.torque, torque_range);
  out.data[7] = 250;
  return out;
}
} // namespace mr2_rover_gazebo
