#include "mr2_can_bus_core/can_device.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <limits>
#include <mutex>
#include <stdexcept>

namespace mr2_devices_robstride {
namespace {
constexpr uint8_t feedback = 2, enable = 3, stop = 4, read_parameter = 17, write_parameter = 18;
constexpr uint16_t run_mode = 0x7005, speed_reference = 0x700A;
constexpr uint32_t reply_mask = CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG | 0x1F00FFFF;
uint16_t little16(const uint8_t *bytes) { return uint16_t(bytes[0]) | uint16_t(bytes[1]) << 8; }
double bipolar(const uint8_t *bytes, double half_range) {
  const auto code = uint16_t(bytes[0]) << 8 | uint16_t(bytes[1]);
  return (double(code) / 65535.0 * 2.0 - 1.0) * half_range;
}
struct Samples {
  std::mutex mutex;
  std::condition_variable arrived;
  uint64_t feedback_serial{0}, mode_serial{0};
  uint8_t drive_state{0}, selected_mode{0}, faults{0};
  double position{0}, velocity{0}, torque{0}, previous_wrapped{0};
  double temperature{std::numeric_limits<double>::quiet_NaN()};
  bool have_position{false};
};
}

class RS06Device final : public CanDevice {
public:
  void configure(const hardware_interface::ComponentInfo &info, rclcpp::Node *node) override {
    logger_ = node ? node->get_logger() : rclcpp::get_logger("rs06");
    auto text = [&](const std::string &key) -> const std::string & {
      const auto it = info.parameters.find(key);
      if (it == info.parameters.end() || it->second.empty())
        throw std::runtime_error("RS06: missing protocol parameter " + key);
      return it->second;
    };
    auto real = [&](const std::string &key) {
      const auto &value = text(key);
      size_t used = 0;
      double n;
      try { n = std::stod(value, &used); }
      catch (const std::exception &) { throw std::runtime_error("RS06: invalid or unknown " + key); }
      if (used != value.size() || !std::isfinite(n))
        throw std::runtime_error("RS06: invalid or unknown " + key);
      return n;
    };
    auto integer = [&](const std::string &key, int low, int high) {
      const double n = real(key);
      if (n < low || n > high || n != std::floor(n))
        throw std::runtime_error("RS06: invalid integer " + key);
      return static_cast<int>(n);
    };
    if (info.command_interfaces.size() != 1 || info.command_interfaces[0].name != "velocity")
      throw std::runtime_error("RS06 requires a velocity command interface");
    motor_ = integer("node_id", 1, 127);
    host_ = info.parameters.count("host_id") ? integer("host_id", 0, 255) : 253;
    if (motor_ == host_) throw std::runtime_error("RS06 host_id must differ from node_id");
    p_range_ = real("feedback_position_half_range_rad");
    v_range_ = real("feedback_velocity_half_range_rad_s");
    t_range_ = real("feedback_torque_half_range_nm");
    position_wrap_period_ = real("feedback_position_wrap_period_rad");
    for (double range : {p_range_, v_range_, t_range_}) {
      if (range <= 0 || !std::isfinite(2 * range))
        throw std::runtime_error("RS06 feedback ranges must be positive and representable");
    }
    if (position_wrap_period_ <= 0)
      throw std::runtime_error("RS06 feedback_position_wrap_period_rad must be positive");
    if (info.parameters.count("activation_timeout_ms"))
      timeout_ms_ = integer("activation_timeout_ms", 1, 10000);
    bus_ = CanBusRegistry::get(text("can_iface"));
    if (!bus_) throw std::runtime_error("RS06 cannot open CAN interface");
    auto samples = samples_;
    const auto position_range = p_range_, velocity_range = v_range_, torque_range = t_range_;
    const auto position_wrap_period = position_wrap_period_;
    for (uint8_t type : {feedback, read_parameter}) {
      const uint32_t reply = CAN_EFF_FLAG | uint32_t(type) << 24 | uint32_t(motor_) << 8 | host_;
      add_filter(bus_, reply, reply_mask,
        [samples, position_range, velocity_range, torque_range, position_wrap_period, type](const can_frame &frame) {
          if (frame.can_dlc != 8) return;
          std::lock_guard<std::mutex> lock(samples->mutex);
          if (type == feedback) {
            const double wrapped = bipolar(frame.data, position_range);
            if (samples->have_position)
              // Native position wrap is independent of the CAN encoding range.
              samples->position += std::remainder(wrapped - samples->previous_wrapped, position_wrap_period);
            else { samples->position = wrapped; samples->have_position = true; }
            samples->previous_wrapped = wrapped;
            samples->velocity = bipolar(frame.data + 2, velocity_range);
            samples->torque = bipolar(frame.data + 4, torque_range);
            samples->temperature = (uint16_t(frame.data[6]) << 8 | uint16_t(frame.data[7])) / 10.0;
            samples->drive_state = (frame.can_id >> 22) & 3;
            samples->faults = (frame.can_id >> 16) & 63;
            ++samples->feedback_serial;
          } else {
            // Type 17 has an error byte in ID[23:16], and two reserved zero bytes.
            if ((frame.can_id & 0x00FF0000) || frame.data[2] || frame.data[3] ||
                little16(frame.data) != run_mode) return;
            samples->selected_mode = frame.data[4];
            ++samples->mode_serial;
          }
          samples->arrived.notify_all();
        });
    }
  }

  bool on_activate() override {
    active_ = false;
    desired_ = 0;
    {
      std::lock_guard<std::mutex> lock(samples_->mutex);
      samples_->have_position = false;
    }
    // run_mode is volatile on the observed firmware. Other stored settings
    // (current, acceleration, protection, watchdog, limits) are left untouched.
    if (!status_exchange(message(stop), 0)) return activation_failed();
    auto mode = parameter(write_parameter, run_mode); mode.data[4] = 2;
    send(mode, bus_);
    {
      std::unique_lock<std::mutex> lock(samples_->mutex);
      const auto previous = samples_->mode_serial;
      send(parameter(read_parameter, run_mode), bus_);
      if (!samples_->arrived.wait_for(lock, std::chrono::milliseconds(timeout_ms_),
          [&] { return samples_->mode_serial != previous; }) || samples_->selected_mode != 2)
        { lock.unlock(); return activation_failed(); }
    }
    if (!status_exchange(speed(0), 0) || !status_exchange(message(enable), 2))
      return activation_failed();
    copy_samples();
    active_ = true;
    return true;
  }

  void on_deactivate() override {
    active_ = false;
    if (bus_) { send(speed(0), bus_); send(message(stop), bus_); }
  }

  void process(const rclcpp::Time &) override {
    copy_samples();
    if (!active_) return;
    // The existing velocity interface treats an unset/nonfinite command as zero.
    const double command = std::isfinite(desired_) ? desired_ : 0.0;
    // The manual defines spd_ref as float32 in [-50, 50] rad/s. Reject an
    // unrepresentable protocol value; do not clamp it to an operating limit.
    if (command < -50.0 || command > 50.0) {
      RCLCPP_ERROR_THROTTLE(logger_, log_clock_, 2000,
                           "RS06 %u spd_ref exceeds the documented CAN field range", unsigned(motor_));
      return;
    }
    send(speed(static_cast<float>(command)), bus_);
  }

  void export_state(double *&position, double *&velocity, double *&effort,
                    double *&temperature) override {
    position = &position_; velocity = &velocity_; effort = &effort_;
    temperature = &temperature_;
  }
  void export_command(double *&command) override { command = &desired_; }

private:
  can_frame message(uint8_t type) const {
    can_frame frame{};
    frame.can_id = CAN_EFF_FLAG | uint32_t(type) << 24 | uint32_t(host_) << 8 | motor_;
    frame.can_dlc = 8;
    return frame;
  }
  can_frame parameter(uint8_t type, uint16_t index) const {
    auto frame = message(type);
    frame.data[0] = index & 255; frame.data[1] = index >> 8;
    return frame;
  }
  can_frame speed(float value) const {
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);
    auto frame = parameter(write_parameter, speed_reference);
    uint32_t bits; std::memcpy(&bits, &value, sizeof(bits));
    for (unsigned i = 0; i < 4; ++i) frame.data[4 + i] = (bits >> (8 * i)) & 255;
    return frame;
  }
  bool status_exchange(const can_frame &frame, uint8_t state) {
    std::unique_lock<std::mutex> lock(samples_->mutex);
    const auto previous = samples_->feedback_serial;
    send(frame, bus_);
    if (!samples_->arrived.wait_for(lock, std::chrono::milliseconds(timeout_ms_),
        [&] { return samples_->feedback_serial != previous &&
                     (samples_->drive_state == state || samples_->faults != 0); })) return false;
    return samples_->drive_state == state && samples_->faults == 0;
  }
  void copy_samples() {
    std::lock_guard<std::mutex> lock(samples_->mutex);
    position_ = samples_->position; velocity_ = samples_->velocity; effort_ = samples_->torque;
    temperature_ = samples_->temperature;
  }
  bool activation_failed() {
    RCLCPP_ERROR(logger_, "RS06 %u did not confirm velocity-mode initialization", unsigned(motor_));
    on_deactivate(); return false;
  }
  std::shared_ptr<Samples> samples_{std::make_shared<Samples>()};
  std::shared_ptr<CanBusManager> bus_;
  rclcpp::Logger logger_{rclcpp::get_logger("rs06")};
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  uint8_t motor_{0}, host_{253};
  int timeout_ms_{1500};
  double p_range_{0}, v_range_{0}, t_range_{0};
  double position_wrap_period_{0};
  double desired_{0}, position_{0}, velocity_{0}, effort_{0};
  double temperature_{std::numeric_limits<double>::quiet_NaN()};
  bool active_{false};
};
}
PLUGINLIB_EXPORT_CLASS(mr2_devices_robstride::RS06Device, CanDevice)
