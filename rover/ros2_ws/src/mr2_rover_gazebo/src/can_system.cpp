// SPDX-License-Identifier: MIT
#include "arm_bus.hpp"
#include "../../mr2_motor_models/configuration.hpp"
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <net/if.h>
#include <sys/socket.h>
#include <unistd.h>
#include <stdexcept>
#include <system_error>
#include <vector>

using namespace gz::sim;
namespace mr2_rover_gazebo {
class CanSystem final : public System, public ISystemConfigure, public ISystemPreUpdate {
  struct Axis {
    Joint joint;
    Firmware fw;
  };
  struct OutputAxis {
    Joint joint;
    OutputActuator fw;
  };
  std::vector<OutputAxis> outputs;
  double elapsed = 0;
  std::vector<Axis> axes;
  std::optional<ArmBus> arm;
  int fd = -1;

public:
  ~CanSystem() override {
    if (fd >= 0)
      close(fd);
  }

  void Configure(const Entity &id, const std::shared_ptr<const sdf::Element> &params,
                 EntityComponentManager &ecm, EventManager &) override {
    const Model model(id);
    const auto iface = params->Get<std::string>("interface");
    if (iface.rfind("vcan", 0) || iface.size() <= 4 ||
        iface.find_first_not_of("0123456789", 4) != std::string::npos)
      throw std::runtime_error("Expected training vcan interface");
    for (auto p = params->FindElement("motor"); p; p = p->GetNextElement("motor")) {
      auto value = [&](const char *name) {
        if (!p->HasElement(name))
          throw std::runtime_error(std::string("Missing ") + name);
        auto v = p->Get<double>(name);
        if (!std::isfinite(v))
          throw std::runtime_error(name);
        return v;
      };
      auto name = p->Get<std::string>("joint");
      Joint joint(model.JointByName(ecm, name));
      if (!joint.Valid(ecm))
        throw std::runtime_error("Missing joint " + name);
      joint.EnablePositionCheck(ecm);
      joint.EnableVelocityCheck(ecm);
      if (params->HasElement("output_actuators")) {
        bool steering = p->Get<std::string>("command_channel") == "angle";
        outputs.push_back({joint, output_actuator(value, steering)});
      } else {
        axes.push_back({joint, motor_firmware(value, p->HasElement("travel"), true,
                                              p->HasElement("host_id"))});
      }
    }
    if (axes.size() + outputs.size() != 8)
      throw std::runtime_error("Expected eight drive and steering actuators");
    if (params->HasElement("legacy_arm"))
      arm.emplace(model, ecm);
    sockaddr_can addr{};
    addr.can_family = AF_CAN;
    addr.can_ifindex = if_nametoindex(iface.c_str());
    fd = socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
    if (!addr.can_ifindex || fd < 0 || bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)))
      throw std::system_error(errno, std::generic_category(), iface);
  }

  void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
    for (auto &[joint, fw] : axes) {
      auto pos = joint.Position(ecm), vel = joint.Velocity(ecm);
      if (pos && !pos->empty())
        fw.position = pos->front();
      if (vel && !vel->empty())
        fw.velocity = vel->front();
    }
    // Serve configuration requests even while paused. Bound work per physics tick.
    can_frame request{};
    for (int n = 0; n < 256 && read(fd, &request, CAN_MTU) == CAN_MTU; ++n) {
      if (arm && arm->firmware.receive(request))
        continue;
      for (auto &axis : outputs)
        axis.fw.receive(request);
      for (auto &axis : axes) {
        auto reply = axis.fw.exchange(request);
        if (reply && write(fd, &*reply, CAN_MTU) != CAN_MTU)
          gzwarn << "Dropped virtual motor reply: " << errno << std::endl;
      }
    }
    if (info.paused)
      return;
    const auto dt = std::chrono::duration<double>(info.dt).count();
    if (arm)
      arm->step(ecm, dt, fd);
    if (!outputs.empty()) {
      elapsed += dt;
      const bool report = elapsed >= .01;
      if (report)
        elapsed = std::fmod(elapsed, .01);
      for (auto &[joint, fw] : outputs) {
        const auto pos = joint.Position(ecm), vel = joint.Velocity(ecm);
        if (!pos || pos->empty() || !vel || vel->empty())
          continue;
        joint.SetVelocity(ecm, {fw.step(dt, pos->front())});
        if (report)
          fw.feedback(pos->front(), vel->front(), [&](const can_frame &frame) {
            if (write(fd, &frame, CAN_MTU) != CAN_MTU)
              gzwarn << "Dropped OutputActuator frame: " << errno << std::endl;
          });
      }
    }
    for (auto &[joint, fw] : axes) {
      auto u = fw.step(std::chrono::duration<double>(info.dt).count());
      if (fw.steering)
        joint.SetVelocity(ecm, {u});
      else
        joint.SetForce(ecm, {u});
    }
  }
};
} // namespace mr2_rover_gazebo
GZ_ADD_PLUGIN(mr2_rover_gazebo::CanSystem, System, ISystemConfigure, ISystemPreUpdate)
