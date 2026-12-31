// SPDX-License-Identifier: MIT
#include "channel.hpp"
#include <hardware_interface/system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mr2_lite_control {
namespace hw = hardware_interface;
using Result = hw::return_type;

class Direct final : public hw::SystemInterface {
  std::shared_ptr<Channel> channel;
  struct Axis {
    std::array<std::string, 3> state;
    std::string command;
    bool enabled = false;
  };
  std::vector<Axis> axes;
  Measurements measurements{};

public:
  hw::CallbackReturn on_init(const hw::HardwareComponentInterfaceParams &params) override {
    if (SystemInterface::on_init(params) != hw::CallbackReturn::SUCCESS ||
        info_.joints.size() > capacity) return hw::CallbackReturn::ERROR;
    channel = Channel::open_file(info_.hardware_parameters.at("channel"), false);
    for (const auto &joint : info_.joints) {
      auto &axis = axes.emplace_back();
      for (const auto &state : joint.state_interfaces) {
        const auto i = state.name == "position" ? 0 : state.name == "velocity" ? 1 : 2;
        axis.state[i] = joint.name + "/" + state.name;
      }
      if (!joint.command_interfaces.empty())
        axis.command = joint.name + "/" + joint.command_interfaces.front().name;
    }
    return hw::CallbackReturn::SUCCESS;
  }

  Result perform_command_mode_switch(const std::vector<std::string> &start,
                                     const std::vector<std::string> &stop) override {
    for (auto &a : axes) {
      if (a.command.empty()) continue;
      if (std::find(stop.begin(), stop.end(), a.command) != stop.end()) a.enabled = false;
      if (std::find(start.begin(), start.end(), a.command) != start.end()) {
        set_command(a.command, a.command == a.state[0] ? get_state<double>(a.state[0]) : 0.);
        a.enabled = true;
      }
    }
    return Result::OK;
  }

  Result read(const rclcpp::Time &, const rclcpp::Duration &) override {
    if (channel->measured.read(measurements)) {
      for (size_t i = 0; i < axes.size(); ++i)
        for (size_t k = 0; k < 3; ++k)
          if (!axes[i].state[k].empty()) set_state(axes[i].state[k], measurements[i][k]);
    }
    return Result::OK;
  }

  Result write(const rclcpp::Time &, const rclcpp::Duration &) override {
    Targets targets;
    targets.fill(std::numeric_limits<double>::quiet_NaN());
    for (size_t i = 0; i < axes.size(); ++i)
      if (axes[i].enabled) targets[i] = get_command<double>(axes[i].command);
    channel->commands.write(targets);
    return Result::OK;
  }
};
}  // namespace mr2_lite_control
PLUGINLIB_EXPORT_CLASS(mr2_lite_control::Direct, hardware_interface::SystemInterface)
