// SPDX-License-Identifier: MIT
#pragma once
#include "arm_firmware.hpp"
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <unistd.h>
namespace mr2_rover_gazebo {
class ArmBus {
  std::vector<gz::sim::Joint> axes;
  double elapsed = 0;
  Angles q = home, v{};

public:
  ArmFirmware firmware;
  ArmBus(const gz::sim::Model &model, gz::sim::EntityComponentManager &ecm) {
    for (size_t i = 0; i < home.size(); ++i) {
      auto &joint = axes.emplace_back(model.JointByName(ecm, armNames[i]));
      if (!joint.Valid(ecm))
        throw std::runtime_error(armNames[i]);
      joint.EnablePositionCheck(ecm);
      joint.EnableVelocityCheck(ecm);
      joint.ResetPosition(ecm, {home[i]});
    }
  }
  void step(gz::sim::EntityComponentManager &ecm, double dt, int fd) {
    firmware.tick(dt);
    for (size_t i = 0; i < axes.size(); ++i) {
      auto p = axes[i].Position(ecm), speed = axes[i].Velocity(ecm);
      if (p && !p->empty())
        q[i] = p->front();
      if (speed && !speed->empty())
        v[i] = speed->front();
    }
    auto target = firmware.target(q);
    for (size_t i = 0; i < axes.size(); ++i)
      axes[i].SetVelocity(ecm, {armSpeed(i, target[i], q[i])});
    elapsed += dt;
    if (elapsed < .01)
      return;
    elapsed = std::fmod(elapsed, .01);
    auto send = [&](const can_frame &f) {
      if (write(fd, &f, CAN_MTU) != CAN_MTU)
        gzwarn << "Dropped arm feedback frame\n";
    };
    for (size_t i = 0; i < axes.size(); ++i)
      send(firmware.feedback(i, q, v));
    send(firmware.config());
    send(firmware.diagnostic());
  }
};
} // namespace mr2_rover_gazebo
