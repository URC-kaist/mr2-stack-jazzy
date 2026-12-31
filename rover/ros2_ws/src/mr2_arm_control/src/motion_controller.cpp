#include "mr2_arm_control/motion_controller.hpp"
namespace mr2::arm {
void MotionController::stop() {
  active = Mode::Stop;
  previous.setZero();
}
Result MotionController::update(const Q &measured, const Command &cmd,
                                double dt, const Chassis &chassis,
                                const Q *reference) {
  const Q &q = reference ? *reference : measured;
  auto hold = [&](std::string reason) {
    stop();
    return Result{measured, reason};
  };
  if (!(dt > 0 && dt <= .05) || !limits.valid(measured) || !limits.valid(q) ||
      !cmd.rate.allFinite())
    return hold("Invalid");
  if (cmd.mode == Mode::Stop || cmd.rate.isZero())
    return hold("Hold");
  // Integrate from the last command to avoid accumulating gravity error.
  // Bound lead over actual feedback and check the full remaining path.
  if (((q - measured).cwiseAbs().array() > .05 * model.speed.array()).any())
    return hold("Tracking error");
  if (active != Mode::Stop && active != cmd.mode)
    return hold("Switching");
  active = cmd.mode;
  const bool cartesian = active == Mode::Cartesian;
  Q v = cmd.rate;
  if (cartesian) {
    if (v.head<3>().norm() > .31 || v.segment<2>(3).cwiseAbs().maxCoeff() > 1)
      return hold("Invalid");
    auto pose = fk.forward(q);
    pose.xyz += dt * v.head<3>();
    pose.pitch += dt * v[3];
    pose.roll += dt * v[4];
    auto target = fk.inverse(pose, q);
    if (!target) {
      if (v[5] == 0)
        return hold("Unreachable");
      previous.head<5>().setZero();
      v.head<5>().setZero();
    } else
      v.head<5>() = (*target - q).head<5>() / dt;
  } else if (active != Mode::Joint)
    return hold("Invalid");
  const Q limited = limits.limit(q, previous, v, dt, cartesian);
  const Q goal = (q + limited * dt).cwiseMax(model.low).cwiseMin(model.high);
  if (!limits.valid(goal))
    return hold("Invalid");
  auto hit = collision.checkMotion(measured, goal, chassis);
  if (!hit.safe)
    return hold("Collision: " + hit.a + " / " + hit.b);
  previous = limited;
  return {goal, limited.isZero() ? "Limit" : "Moving"};
}
} // namespace mr2::arm
