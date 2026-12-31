#include "mr2_arm_control/motion_controller.hpp"
#include <fstream>
#include <mr2_action_interface/msg/arm_jog.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
using namespace std::chrono_literals;
namespace mr2::arm {
using Jog = mr2_action_interface::msg::ArmJog;
using State = sensor_msgs::msg::JointState;
using Position = std_msgs::msg::Float64;
using Text = std_msgs::msg::String;
using Clock = std::chrono::steady_clock;

class ArmNode final : public rclcpp::Node {
public:
  ArmNode() : Node("arm_control_node"), model(load()), controller(model) {
    for (int i = 0; i < 6; i++)
      outputs[i] = create_publisher<Position>(
          "arm_2027/J" + std::to_string(i + 1) + "/cmd_pos", 1);
    status = create_publisher<Text>("arm_2027/status", 1);
    feedback = create_subscription<State>(
        "joint_states", rclcpp::SensorDataQoS().keep_last(16),
        [this](State::ConstSharedPtr s) { observe(*s); });
    commands = create_subscription<Jog>(
        "arm_2027/jog", 1, [this](Jog::ConstSharedPtr msg) {
          auto stamp = rclcpp::Time(msg->stamp);
          auto age = (now() - stamp).seconds();
          if (msg->mode == Jog::STOP || stamp.nanoseconds() == 0 ||
              age < -.05 || age > .2 || !ready()) {
            command = {};
            return;
          }
          command.mode = static_cast<Mode>(msg->mode);
          command.rate = Eigen::Map<const Q>(msg->rates.data());
          received = Clock::now();
        });
    initializing = declare_parameter<bool>("initialize_simulation", false);
    timer = rclcpp::create_timer(this, get_clock(), 10ms, [this] { tick(); });
  }

private:
  ArmModel load() {
    auto xml = declare_parameter<std::string>("robot_description", "");
    std::ifstream input(declare_parameter<std::string>("config_path", ""));
    if (!input)
      throw std::invalid_argument("Missing arm control configuration");
    return ArmModel::load(
        xml, std::string(std::istreambuf_iterator<char>(input), {}));
  }
  void observe(const State &s) {
    if (s.name.size() != s.position.size())
      return;
    Q sample;
    unsigned mask = 0;
    for (size_t i = 0; i < s.name.size(); ++i) {
      const auto &name = s.name[i];
      const auto v = s.position[i];
      if (name.size() == 2 && name[0] == 'J' && name[1] >= '1' &&
          name[1] <= '6') {
        int j = name[1] - '1';
        if (!std::isfinite(v) || mask & (1u << j) || v < model.low[j] - .001 ||
            v > model.high[j] + .001) {
          observed = {};
          return;
        }
        sample[j] = std::clamp(v, model.low[j], model.high[j]);
        mask |= 1u << j;
      } else if (chassis.count(name) && std::isfinite(v)) {
        chassis[name] = v;
        updated[name] = Clock::now();
      }
    }
    if (mask == 63) {
      q = sample;
      observed = Clock::now();
    }
  }
  bool ready() const {
    auto t = Clock::now();
    if (t - observed > 300ms || updated.size() != chassis.size())
      return false;
    for (const auto &item : updated)
      if (t - item.second > 500ms)
        return false;
    return true;
  }
  void report(const std::string &state) {
    if (last_status != state || Clock::now() - reported > 250ms) {
      Text msg;
      msg.data = state;
      status->publish(msg);
      last_status = state;
      reported = Clock::now();
    }
  }
  void tick() {
    const auto start = Clock::now();
    const auto stamp = now().nanoseconds();
    double dt = (stamp - last_tick) * 1e-9;
    last_tick = stamp;
    // Gazebo moves J3 from zero to its configured initial position on spawn.
    if (initializing) {
      command = {};
      const Q home = (Q() << 0, 0, M_PI_2, 0, 0, 0).finished();
      publish(home);
      if (!ready() || (q - home).cwiseAbs().maxCoeff() > .002) {
        settled = 0;
        report("Initializing simulation");
        return;
      }
      if (!settled)
        settled = stamp;
      if (stamp - settled < 150000000)
        return;
      initialized = true;
      held = home;
      initializing = false;
    }
    if (!ready()) {
      command = {};
      controller.stop();
      report("Waiting for feedback");
      return;
    }
    if (dt <= 0 || dt > .05 || start - received > 250ms)
      command = {};
    if (!initialized)
      held = q;
    if (command.mode == Mode::Stop && !active) {
      if (initialized)
        publish(held);

      report("Hold");
      return;
    }
    auto result = controller.update(q, command, dt, chassis, &held);
    active = command.mode != Mode::Stop;
    if (Clock::now() - start > 10ms) {
      result = {q, "Cycle overrun"};
      command = {};
      controller.stop();
    }
    // Stop sends a final measured hold. Never keep integrating an old target.
    initialized = true;
    held = result.goal;
    publish(held);
    report(result.status);
  }
  void publish(const Q &goal) {
    for (int i = 0; i < 6; i++) {
      Position msg;
      msg.data = goal[i];
      outputs[i]->publish(msg);
    }
  }
  bool initializing = false, initialized = false;
  int64_t settled = 0;
  Q held = Q::Zero();
  ArmModel model;
  MotionController controller;
  Q q = Q::Zero();
  Chassis chassis = {{"left_rocker_joint", 0}, {"right_rocker_joint", 0},
                     {"fl_steering_joint", 0}, {"fr_steering_joint", 0},
                     {"rl_steering_joint", 0}, {"rr_steering_joint", 0}};
  std::map<std::string, Clock::time_point> updated;
  Command command;
  Clock::time_point received{}, observed{}, reported{};
  std::string last_status;
  int64_t last_tick = 0;
  bool active = false;
  std::array<rclcpp::Publisher<Position>::SharedPtr, 6> outputs;
  rclcpp::Publisher<Text>::SharedPtr status;
  rclcpp::Subscription<State>::SharedPtr feedback;
  rclcpp::Subscription<Jog>::SharedPtr commands;
  rclcpp::TimerBase::SharedPtr timer;
};
} // namespace mr2::arm
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mr2::arm::ArmNode>());
  rclcpp::shutdown();
}
