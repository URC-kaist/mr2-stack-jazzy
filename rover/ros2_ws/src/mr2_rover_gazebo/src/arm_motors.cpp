// SPDX-License-Identifier: MIT
#include "arm_firmware.hpp"
#include <gz/sim/Joint.hh>
#include <gz_ros2_control/gz_system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mr2_rover_gazebo {
namespace hw = hardware_interface;
class ArmMotors final : public gz_ros2_control::GazeboSimSystemInterface {
  sim::EntityComponentManager *world = nullptr;
  std::vector<gz::sim::Joint> axes;
  Angles q = home;

public:
  bool initSim(rclcpp::Node::SharedPtr &, std::map<std::string, sim::Entity> &joints,
               const hw::HardwareInfo &info, sim::EntityComponentManager &ecm,
               unsigned int) override {
    world = &ecm;
    if (info.joints.size() != home.size())
      return false;
    for (size_t i = 0; i < home.size(); ++i) {
      if (info.joints[i].name != armNames[i] || !joints.count(armNames[i]))
        return false;
      auto &joint = axes.emplace_back(joints.at(armNames[i]));
      joint.EnablePositionCheck(ecm);
      joint.EnableVelocityCheck(ecm);
      joint.ResetPosition(ecm, {home[i]});
    }
    return true;
  }

  hw::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override {
    for (size_t i = 0; i < axes.size(); ++i) {
      auto pos = axes[i].Position(*world), vel = axes[i].Velocity(*world);
      if (pos && !pos->empty())
        q[i] = pos->front();
      auto prefix = std::string(armNames[i]) + "/";
      set_state(prefix + "position", q[i]);
      set_state(prefix + "velocity", vel && !vel->empty() ? vel->front() : 0.);
    }
    return hw::return_type::OK;
  }

  hw::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override {
    for (size_t i = 0; i < axes.size(); ++i) {
      auto target = get_command<double>(std::string(armNames[i]) + "/position");
      axes[i].SetVelocity(*world, {armSpeed(i, target, q[i])});
    }
    return hw::return_type::OK;
  }
};
} // namespace mr2_rover_gazebo
PLUGINLIB_EXPORT_CLASS(mr2_rover_gazebo::ArmMotors, gz_ros2_control::GazeboSimSystemInterface)
