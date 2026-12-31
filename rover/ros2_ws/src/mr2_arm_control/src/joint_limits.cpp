#include "mr2_arm_control/joint_limits.hpp"
namespace mr2::arm {
bool JointLimits::valid(const Q &q) const {
  return q.allFinite() && (q.array() >= m.low.array()).all() &&
         (q.array() <= m.high.array()).all();
}
double JointLimits::computeVelocityScale(const Q &v, const Q &bound) {
  double scale = 1.;
  for (int i = 0; i < 5; i++)
    if (std::abs(v[i]) > bound[i])
      scale = std::min(scale, bound[i] / std::abs(v[i]));
  return scale;
}
Q JointLimits::limit(const Q &q, const Q &previous, Q v, double dt,
                     bool cartesian) const {
  if (!valid(q) || !previous.allFinite() || !v.allFinite() ||
      !std::isfinite(dt) || dt <= 0)
    return Q::Zero();
  Q positive, negative, bound;
  for (int i = 0; i < 6; i++) {
    // Leave space for this step plus braking at the configured acceleration.
    auto cap = [&](double d) {
      const double dv = m.accel[i] * dt;
      return std::min(m.speed[i], std::sqrt(dv * dv + 2 * m.accel[i] * d) - dv);
    };
    positive[i] = cap(m.high[i] - q[i]);
    negative[i] = cap(q[i] - m.low[i]);
    bound[i] = v[i] > 0 ? positive[i] : negative[i];
  }
  if (cartesian)
    v.head<5>() *= computeVelocityScale(v, bound);
  v = v.cwiseMin(positive).cwiseMax(-negative);
  // Slew together for task-space requests. J6 has an independent rate.
  Q delta = v - previous;
  const Q dv = m.accel * dt;
  if (cartesian)
    delta.head<5>() *= computeVelocityScale(delta, dv);
  Q out = previous + delta.cwiseMin(dv).cwiseMax(-dv);
  // At an unexpected measured limit, travel bounds override slew limits.
  return out.cwiseMax(-negative).cwiseMin(positive);
}
} // namespace mr2::arm
