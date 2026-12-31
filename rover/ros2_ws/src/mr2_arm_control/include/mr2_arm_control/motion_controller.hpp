#pragma once
#include "collision_checker.hpp"
#include "joint_limits.hpp"
namespace mr2::arm {
enum class Mode { Stop, Joint, Cartesian };
struct Command {
  Mode mode = Mode::Stop;
  Q rate = Q::Zero();
};
struct Result {
  Q goal;
  std::string status;
};
class MotionController {
  ArmModel model;
  Kinematics fk;
  JointLimits limits;
  CollisionChecker collision;
  Mode active = Mode::Stop;
  Q previous = Q::Zero();

public:
  explicit MotionController(const ArmModel &m)
      : model(m), fk(m), limits(m), collision(m) {}
  void stop();
  Result update(const Q &measured, const Command &cmd, double dt,
                const Chassis &chassis = {}, const Q *reference = nullptr);
};
} // namespace mr2::arm
