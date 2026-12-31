// SPDX-License-Identifier: MIT
#include "channel.hpp"
#include "arm_firmware.hpp"
#include "configuration.hpp"
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

namespace py = pybind11;
namespace mr2_lite_control {
using namespace mr2_rover_gazebo;
using Values = std::map<std::string, double>;

class Motors {
  std::map<std::string, Firmware> axes;
  std::map<std::string, OutputActuator> outputs;
  std::optional<ArmFirmware> arm;
  double elapsed = 0;

public:
  Motors(bool modern, bool legacy_arm, bool can, const std::map<std::string, Values> &params) {
    if (params.size() != 8)
      throw std::invalid_argument("Expected eight wheel and steering motors");
    for (auto &[name, fields] : params) {
      auto value = [&](const char *key) {
        double v = fields.at(key);
        if (!std::isfinite(v)) throw std::invalid_argument(name + ": " + key);
        return v;
      };
      bool steering = name.find("_steering_joint") != std::string::npos;
      if (modern)
        axes.emplace(name, motor_firmware(value, steering, can, fields.count("host_id")));
      else
        outputs.emplace(name, output_actuator(value, steering));
    }
    if (legacy_arm) arm.emplace();
  }

  double direct(const std::string &name, double target, double q, double v, double dt) {
    const bool valid = std::isfinite(target);
    if (name.rfind("arm_", 0) == 0) return valid ? target : q;
    if (!outputs.empty()) {
      auto &fw = outputs.at(name);
      fw.armed = valid;
      fw.target = target;
      fw.age = 0;
      return fw.step(dt, q);
    }
    auto &fw = axes.at(name);
    fw.enabled = valid;
    fw.target = target;
    fw.age = 0;
    fw.position = q;
    fw.velocity = v;
    return fw.step(dt);
  }

  // The Python caller owns the validated, nonblocking vcan descriptor.
  Values advance(int fd, const Values &q, const Values &v, double dt) {
    Values commands;
    auto send = [&](const can_frame &frame) {
      if (write(fd, &frame, CAN_MTU) != CAN_MTU)
        throw std::system_error(errno, std::generic_category(), "virtual motor reply");
    };
    for (auto &[name, fw] : axes) {
      fw.position = q.at(name);
      fw.velocity = v.at(name);
    }
    can_frame request{};
    for (int n = 0; n < 256; ++n) {
      if (read(fd, &request, CAN_MTU) != CAN_MTU) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        throw std::system_error(errno, std::generic_category(), "virtual motor request");
      }
      if (arm && arm->receive(request)) continue;
      for (auto &[name, fw] : outputs) fw.receive(request);
      for (auto &[name, fw] : axes)
        if (auto reply = fw.exchange(request)) send(*reply);
    }
    for (auto &[name, fw] : axes) commands[name] = fw.step(dt);

    elapsed += dt;
    const bool report = elapsed >= .01;
    if (report) elapsed = std::fmod(elapsed, .01);
    for (auto &[name, fw] : outputs) {
      commands[name] = fw.step(dt, q.at(name));
      if (report) fw.feedback(q.at(name), v.at(name), send);
    }
    if (arm) {
      arm->tick(dt);
      Angles position, velocity;
      for (size_t i = 0; i < armNames.size(); ++i) {
        position[i] = q.at(armNames[i]);
        velocity[i] = v.at(armNames[i]);
      }
      auto target = arm->target(position);
      for (size_t i = 0; i < armNames.size(); ++i) {
        commands[armNames[i]] = target[i];
        if (report) send(arm->feedback(i, position, velocity));
      }
      if (report) {
        send(arm->config());
        send(arm->diagnostic());
      }
    }
    return commands;
  }
};

PYBIND11_MODULE(mr2_lite_motors, m) {
  py::class_<Motors>(m, "Motors")
      .def(py::init<bool, bool, bool, const std::map<std::string, Values> &>())
      .def("direct", &Motors::direct)
      .def("advance", &Motors::advance);
  py::class_<Channel, std::shared_ptr<Channel>>(m, "Channel")
      .def(py::init([](const std::string &path) { return Channel::open_file(path, true); }))
      .def("exchange", [](Channel &ch, const std::vector<Sample> &in) {
        if (in.size() > capacity) throw std::invalid_argument("Too many Lite joints");
        Measurements readings{};
        std::copy(in.begin(), in.end(), readings.begin());
        ch.measured.write(readings);
        Targets targets;
        targets.fill(std::numeric_limits<double>::quiet_NaN());
        ch.commands.read(targets);
        return std::vector<double>(targets.begin(), targets.begin() + in.size());
      });
}
}  // namespace mr2_lite_control
