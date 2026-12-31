// SPDX-License-Identifier: MIT
#include "dynamics.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz_ros2_control/gz_system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace mr2_rover_gazebo
{
namespace hw = hardware_interface;
namespace comp = gz::sim::components;
using Result = hw::return_type;

struct Axis : Dynamics
{
  gz::sim::Entity entity;
  std::string position, velocity, effort, command;
  bool steering = false;
  bool enabled = false;
};

class Motors final : public gz_ros2_control::GazeboSimSystemInterface
{
  gz::sim::EntityComponentManager * world_ = nullptr;
  std::vector<Axis> axes_;
  int64_t previous_ns_ = -1;

  template<typename Component>
  double sample(gz::sim::Entity id) const
  {
    const auto * data = world_->Component<Component>(id);
    return data && !data->Data().empty() ? data->Data().front() : 0.0;
  }

public:
  bool initSim(rclcpp::Node::SharedPtr & node, std::map<std::string, sim::Entity> & joints,
    const hw::HardwareInfo & info, sim::EntityComponentManager & world, unsigned int) override
  {
    world_ = &world;
    axes_.clear();
    for (const auto & joint : info.joints) {
      Axis a;
      const auto key = joint.name + "/";
      try {
        a.entity = joints.at(joint.name);
        a.position = key + "position";
        a.velocity = key + "velocity";
        if (!joint.command_interfaces.empty()) {
          auto parameter = [&](const std::string & name) {
            const double v = std::stod(joint.parameters.at(name));
            if (!(v > 0 && std::isfinite(v))) {
              throw std::invalid_argument(name);
            }
            return v;
          };
          const auto & mode = joint.command_interfaces.front().name;
          a.command = key + mode;
          a.speed = parameter("speed");
          a.accel = parameter("acceleration");
          if (mode == "position") {
            a.steering = true;
            a.decel = parameter("deceleration");
            a.travel = parameter("travel");
          } else if (mode == "velocity") {
            a.effort = key + "effort";
            a.torque_limit = parameter("torque_limit");
            a.kp = parameter("kp");
            a.ki = parameter("ki");
          } else {
            throw std::invalid_argument(mode);
          }
        }
      } catch (const std::exception & e) {
        RCLCPP_ERROR(node->get_logger(), "Invalid motor configuration for %s: %s",
          joint.name.c_str(), e.what());
        return false;
      }
      world.ComponentDefault<comp::JointPosition>(a.entity);
      world.ComponentDefault<comp::JointVelocity>(a.entity);
      axes_.push_back(a);
    }
    return true;
  }

  Result perform_command_mode_switch(const std::vector<std::string> & start,
    const std::vector<std::string> & stop) override
  {
    for (auto & a : axes_) {
      if (a.command.empty()) {continue;}
      if (std::find(stop.begin(), stop.end(), a.command) != stop.end()) {
        a.enabled = false;
        a.reference = a.integral = a.torque = 0;
      }
      if (std::find(start.begin(), start.end(), a.command) != start.end()) {
        set_command(a.command, a.steering ? sample<comp::JointPosition>(a.entity) : 0.0);
        a.enabled = true;
      }
    }
    return Result::OK;
  }

  Result read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    for (const auto & a : axes_) {
      set_state(a.position, sample<comp::JointPosition>(a.entity));
      set_state(a.velocity, sample<comp::JointVelocity>(a.entity));
      if (!a.effort.empty()) {set_state(a.effort, a.torque);}
    }
    return Result::OK;
  }

  Result write(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    // gz_ros2_control may write every physics tick between controller reads.
    const auto now = time.nanoseconds();
    const double dt = previous_ns_ < 0 ? 0.0 : (now - previous_ns_) * 1e-9;
    previous_ns_ = now;
    for (auto & a : axes_) {
      if (a.command.empty()) {continue;}  // Both rocker joints are passive.
      const double target = get_command<double>(a.command);
      const bool active = a.enabled && std::isfinite(target) && dt >= 0;
      if (!active) {a.reference = a.integral = a.torque = 0;}
      if (a.steering) {
        const double v = active ?
          a.steer(target, sample<comp::JointPosition>(a.entity), dt) : 0.0;
        world_->SetComponentData<comp::JointVelocityCmd>(a.entity, {v});
      } else {
        const double tau = active ?
          a.drive(target, sample<comp::JointVelocity>(a.entity), dt) : 0.0;
        world_->SetComponentData<comp::JointForceCmd>(a.entity, {tau});
      }
    }
    return Result::OK;
  }
};
}  // namespace mr2_rover_gazebo

PLUGINLIB_EXPORT_CLASS(mr2_rover_gazebo::Motors, gz_ros2_control::GazeboSimSystemInterface)
