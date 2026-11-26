#include "mr2_can_bus_core/can_device.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <mutex>
#include <stdexcept>

namespace mr2_devices_gim6010 {
namespace {
constexpr double tau = 6.28318530717958647692;
constexpr uint8_t position_query = 0xA3, velocity_query = 0xA2;
constexpr uint8_t status_query = 0xAE, position_command = 0xDA, disable = 0xCF;
constexpr uint8_t profile_acceleration = 0xD0, profile_deceleration = 0xD1;

uint32_t unsigned_le(const uint8_t *p) {
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 |
         uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}
int32_t signed_le(const uint8_t *p) { return static_cast<int32_t>(unsigned_le(p)); }
struct Reception {
  std::mutex mutex;
  std::condition_variable ready;
  std::array<uint64_t, 256> serial{};
  int32_t counts{0}, speed{0};
  uint32_t acceleration{0}, deceleration{0};
  uint8_t mode{0}, fault{0};
  double temperature{std::numeric_limits<double>::quiet_NaN()};
};
}

// GDZ CAN protocol: A3/DA multi-turn position, A2 speed, AE/CF mode/fault.
// D0/D1 are volatile firmware trajectory settings, reapplied on activation.
// Unit conversion is supplied per motor; built-in reduction is never assumed.
class GIM6010Device final : public CanDevice {
public:
  void configure(const hardware_interface::ComponentInfo &info,
                 rclcpp::Node *node) override {
    logger_ = node ? node->get_logger() : rclcpp::get_logger("gim6010");
    auto required = [&](const std::string &key) -> const std::string & {
      auto it = info.parameters.find(key);
      if (it == info.parameters.end() || it->second.empty())
        throw std::runtime_error("GIM: missing conversion/connection parameter " + key);
      return it->second;
    };
    auto number = [&](const std::string &key) {
      const auto &text = required(key);
      size_t n = 0;
      double value;
      try { value = std::stod(text, &n); }
      catch (const std::exception &) { throw std::runtime_error("GIM: invalid or unknown " + key); }
      if (n != text.size() || !std::isfinite(value))
        throw std::runtime_error("GIM: invalid or unknown " + key);
      return value;
    };
    if (info.command_interfaces.size() != 1 || info.command_interfaces[0].name != "position")
      throw std::runtime_error("GIM requires a position command interface");
    const double address = number("node_id");
    if (address < 1 || address > 254 || address != std::floor(address))
      throw std::runtime_error("GIM node_id must be an integer in 1..254");
    address_ = static_cast<uint16_t>(address);
    counts_per_turn_ = number("position_counts_per_output_turn");
    speed_reduction_ = number("speed_feedback_reduction");
    zero_ = number("zero_offset_rad");
    if (counts_per_turn_ <= 0 || speed_reduction_ <= 0 ||
        !std::isfinite(tau / counts_per_turn_ * double(INT32_MAX)) ||
        !std::isfinite(tau / (6000.0 * speed_reduction_) * double(INT32_MAX)))
      throw std::runtime_error("GIM conversion factors must be positive and representable");
    auto profile_value = [&](const std::string &key) {
      // D0/D1 use unsigned 0.01 rpm/s: 180 deg/s^2 = 30 rpm/s = 3000.
      const double raw = (info.parameters.count(key) ? number(key) : 180.0) * (100.0 / 6.0);
      if (!std::isfinite(raw) || raw < 0.5 || raw > UINT32_MAX)
        throw std::runtime_error("GIM invalid profile acceleration/deceleration " + key);
      return static_cast<uint32_t>(std::llround(raw));
    };
    acceleration_ = profile_value("profile_acceleration_deg_s2");
    deceleration_ = profile_value("profile_deceleration_deg_s2");
    auto wait = info.parameters.find("activation_timeout_ms");
    if (wait != info.parameters.end()) {
      size_t n = 0;
      timeout_ms_ = std::stoi(wait->second, &n);
      if (n != wait->second.size() || timeout_ms_ <= 0)
        throw std::runtime_error("GIM invalid activation_timeout_ms");
    }
    bus_ = CanBusRegistry::get(required("can_iface"));
    if (!bus_) throw std::runtime_error("GIM cannot open CAN interface");
    auto state = reception_;
    add_filter(bus_, address_, CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG | CAN_SFF_MASK,
      [state](const can_frame &frame) {
        const auto opcode = frame.data[0];
        const bool position = opcode == position_query || opcode == position_command;
        const bool status = opcode == status_query || opcode == disable;
        const bool profile = opcode == profile_acceleration || opcode == profile_deceleration;
        if (!((position && frame.can_dlc == 7) ||
              (opcode == velocity_query && frame.can_dlc == 5) ||
              (status && frame.can_dlc == 8) || (profile && frame.can_dlc == 5))) return;
        std::lock_guard<std::mutex> lock(state->mutex);
        if (position) state->counts = signed_le(frame.data + 3);
        if (opcode == velocity_query) state->speed = signed_le(frame.data + 1);
        if (opcode == profile_acceleration) state->acceleration = unsigned_le(frame.data + 1);
        if (opcode == profile_deceleration) state->deceleration = unsigned_le(frame.data + 1);
        if (status) {
          state->temperature = frame.data[5];  // AE/CF report unsigned degrees C.
          state->mode = frame.data[6]; state->fault = frame.data[7];
        }
        ++state->serial[opcode];
        state->ready.notify_all();
      });
  }

  bool on_activate() override {
    active_ = false;
    desired_ = std::numeric_limits<double>::quiet_NaN();
    if (!request(disable) || !status_is(0) ||
        !set_profile(profile_acceleration, acceleration_) ||
        !set_profile(profile_deceleration, deceleration_) ||
        !request(position_query) || !request(velocity_query))
      return fail_activation();
    copy_state();
    hold_ = position_;
    can_frame initial{};
    if (!make_target(hold_, initial) || !exchange(initial, position_command) ||
        !request(status_query) || !(status_is(4) || status_is(6))) return fail_activation();
    // The CAN manual lists position mode 4; the bench firmware reports 6 for
    // trapezoidal control. A DA acknowledgement is required in either case.
    copy_state();
    active_ = true;
    status_poll_count_ = 0;
    next_poll_ = std::chrono::steady_clock::now();
    return true;
  }

  void on_deactivate() override {
    active_ = false;
    if (bus_) send(query(disable), bus_);
  }

  void process(const rclcpp::Time &) override {
    copy_state();
    if (!active_) return;
    // NaN is the existing CanDevice convention for an unset position command.
    const double target = std::isnan(desired_) ? hold_ : desired_;
    can_frame frame{};
    if (make_target(target, frame)) {
      hold_ = target;
      send(frame, bus_);
    } else {
      RCLCPP_ERROR_THROTTLE(logger_, log_clock_, 2000,
                           "GIM %u position is outside signed CAN count representation", unsigned(address_));
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= next_poll_) {
      send(query(position_query), bus_);
      send(query(velocity_query), bus_);
      // Reuse the existing 20 ms poll schedule: request temperature at ~5 Hz.
      if (++status_poll_count_ == 10) {
        send(query(status_query), bus_);
        status_poll_count_ = 0;
      }
      next_poll_ = now + std::chrono::milliseconds(20);
    }
  }

  void export_state(double *&position, double *&velocity, double *&effort,
                    double *&temperature) override {
    position = &position_; velocity = &velocity_; effort = &effort_;
    temperature = &temperature_;
  }
  void export_command(double *&command) override { command = &desired_; }

private:
  can_frame query(uint8_t opcode) const {
    can_frame frame{};
    frame.can_id = 0x100 | address_; frame.can_dlc = 1; frame.data[0] = opcode;
    return frame;
  }
  bool make_target(double angle, can_frame &frame) const {
    const double raw = (angle + zero_) * counts_per_turn_ / tau;
    if (!std::isfinite(raw) || raw < INT32_MIN || raw > INT32_MAX) return false;
    const auto value = static_cast<uint32_t>(static_cast<int32_t>(std::llround(raw)));
    frame = query(position_command); frame.can_dlc = 6;
    frame.data[1] = 0;  // DA absolute multi-turn position, never relative.
    for (unsigned i = 0; i < 4; ++i) frame.data[i + 2] = (value >> (8 * i)) & 255;
    return true;
  }
  bool set_profile(uint8_t opcode, uint32_t value) {
    auto frame = query(opcode);
    frame.can_dlc = 5;
    for (unsigned i = 0; i < 4; ++i) frame.data[i + 1] = (value >> (8 * i)) & 255;
    auto matches = [&] {
      std::lock_guard<std::mutex> lock(reception_->mutex);
      return (opcode == profile_acceleration ? reception_->acceleration : reception_->deceleration) == value;
    };
    // Confirm both the write response and an independent parameter readback.
    return exchange(frame, opcode) && matches() && request(opcode) && matches();
  }
  bool request(uint8_t opcode) { return exchange(query(opcode), opcode); }
  bool exchange(const can_frame &frame, uint8_t response) {
    std::unique_lock<std::mutex> lock(reception_->mutex);
    const auto previous = reception_->serial[response];
    send(frame, bus_);
    return reception_->ready.wait_for(lock, std::chrono::milliseconds(timeout_ms_),
      [&] { return reception_->serial[response] != previous; });
  }
  bool status_is(uint8_t mode) {
    std::lock_guard<std::mutex> lock(reception_->mutex);
    return reception_->mode == mode && reception_->fault == 0;
  }
  void copy_state() {
    std::lock_guard<std::mutex> lock(reception_->mutex);
    position_ = reception_->counts * (tau / counts_per_turn_) - zero_;
    velocity_ = reception_->speed * (tau / (6000.0 * speed_reduction_));
    temperature_ = reception_->temperature;
  }
  bool fail_activation() {
    RCLCPP_ERROR(logger_, "GIM %u did not confirm initialization", unsigned(address_));
    on_deactivate(); return false;
  }
  std::shared_ptr<Reception> reception_{std::make_shared<Reception>()};
  std::shared_ptr<CanBusManager> bus_;
  rclcpp::Logger logger_{rclcpp::get_logger("gim6010")};
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  std::chrono::steady_clock::time_point next_poll_;
  uint16_t address_{0};
  unsigned status_poll_count_{0};
  uint32_t acceleration_{3000}, deceleration_{3000};
  int timeout_ms_{1500};
  double counts_per_turn_{0}, speed_reduction_{0}, zero_{0};
  double position_{0}, velocity_{0}, effort_{0}, hold_{0};
  double temperature_{std::numeric_limits<double>::quiet_NaN()};
  double desired_{std::numeric_limits<double>::quiet_NaN()};
  bool active_{false};
};
}
PLUGINLIB_EXPORT_CLASS(mr2_devices_gim6010::GIM6010Device, CanDevice)
