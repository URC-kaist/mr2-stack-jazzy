#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include "control_msgs/msg/dynamic_joint_state.hpp"
#include "controller_interface/controller_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_publisher.hpp"

namespace mr2_rover_control {

// Read-only telemetry: no command interfaces or temperature protection policy.
class MotorTemperatureBroadcaster final : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override {
    try {
      auto_declare<std::vector<std::string>>("joints", {});
      auto_declare<double>("publish_rate", 5.0);
      auto_declare<std::string>("topic", "/motor_temperatures");
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", ex.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override {
    controller_interface::InterfaceConfiguration result;
    result.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    const auto joints = get_node()->get_parameter("joints").as_string_array();
    for (const auto &joint : joints)
      result.names.push_back(joint + "/temperature");
    return result;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override {
    joints_ = get_node()->get_parameter("joints").as_string_array();
    const auto rate = get_node()->get_parameter("publish_rate").as_double();
    const auto topic = get_node()->get_parameter("topic").as_string();
    const std::unordered_set<std::string> unique(joints_.begin(), joints_.end());
    if (joints_.empty() || unique.size() != joints_.size() || unique.count("") ||
        !std::isfinite(rate) || rate <= 0 || !std::isfinite(1.0 / rate) || topic.empty()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid motor temperature joints, publish_rate or topic");
      return controller_interface::CallbackReturn::ERROR;
    }
    publish_period_ = 1.0 / rate;
    try {
      auto publisher = get_node()->create_publisher<Message>(topic, rclcpp::QoS(10));
      publisher_ = std::make_unique<realtime_tools::RealtimePublisher<Message>>(publisher);
      std::lock_guard<realtime_tools::RealtimePublisher<Message>> lock(*publisher_);
      publisher_->msg_.joint_names = joints_;
      publisher_->msg_.interface_values.resize(joints_.size());
      for (auto &entry : publisher_->msg_.interface_values) {
        entry.interface_names = {"temperature"};
        entry.values = {std::numeric_limits<double>::quiet_NaN()};
      }
    } catch (const std::exception &ex) {
      RCLCPP_ERROR(get_node()->get_logger(), "%s", ex.what());
      return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override {
    indices_.clear();
    for (const auto &joint : joints_) {
      const auto found = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
        [&](const auto &interface) { return interface.get_name() == joint + "/temperature"; });
      if (found == state_interfaces_.end()) return controller_interface::CallbackReturn::ERROR;
      indices_.push_back(std::distance(state_interfaces_.begin(), found));
    }
    elapsed_ = publish_period_;  // Publish the initial state at the first update.
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::return_type update(
      const rclcpp::Time &time, const rclcpp::Duration &period) override {
    const double dt = period.seconds();
    if (std::isfinite(dt) && dt > 0) elapsed_ += dt;
    if (elapsed_ >= publish_period_ && publisher_->trylock()) {
      publisher_->msg_.header.stamp = time;
      for (size_t i = 0; i < indices_.size(); ++i)
        publisher_->msg_.interface_values[i].values[0] =
          state_interfaces_[indices_[i]].get_optional().value_or(
            std::numeric_limits<double>::quiet_NaN());
      publisher_->unlockAndPublish();
      elapsed_ = std::fmod(elapsed_, publish_period_);
    }
    return controller_interface::return_type::OK;
  }

private:
  using Message = control_msgs::msg::DynamicJointState;
  std::vector<std::string> joints_;
  std::vector<size_t> indices_;
  double publish_period_{0.2}, elapsed_{0.0};
  std::unique_ptr<realtime_tools::RealtimePublisher<Message>> publisher_;
};
}

PLUGINLIB_EXPORT_CLASS(mr2_rover_control::MotorTemperatureBroadcaster,
                      controller_interface::ControllerInterface)
