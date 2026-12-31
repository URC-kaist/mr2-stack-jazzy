#include "mr2_arm_control/kinematics.hpp"
namespace mr2::arm {
namespace {
auto pitch(double q) { return Eigen::AngleAxisd(q, Vec::UnitY()); }
auto roll(double q) { return Eigen::AngleAxisd(q, Vec::UnitZ()); }
} // namespace
Pose Kinematics::forward(const Q &q) const {
  const double p = q[1] + q[2] + q[3];
  return {m.shoulder + Vec(0, q[0], 0) + pitch(q[1]) * m.upper +
              pitch(q[1] + q[2]) * m.forearm +
              pitch(p) * (m.wrist + roll(q[4]) * m.tcp),
          M_PI / 2 - p, q[4]};
}
std::optional<Q> Kinematics::inverse(const Pose &goal, const Q &seed) const {
  if (!seed.allFinite() || !goal.xyz.allFinite() ||
      !std::isfinite(goal.pitch) || !std::isfinite(goal.roll))
    return {};
  const double p = M_PI / 2 - goal.pitch;
  // Subtract the complete rotated wrist and TCP offsets before solving the
  // plane.
  const Vec w =
      goal.xyz - m.shoulder - pitch(p) * (m.wrist + roll(goal.roll) * m.tcp);
  const double a = std::hypot(m.upper.x(), m.upper.z()), b = m.forearm.z();
  const double alpha = std::atan2(m.upper.x(), m.upper.z());
  const double c =
      (w.x() * w.x() + w.z() * w.z() - a * a - b * b) / (2 * a * b);
  if (!std::isfinite(c) || std::abs(c) > 1 + 1e-10)
    return {};
  // Stay on the measured elbow branch. No switch at full extension.
  const double gamma = std::copysign(std::acos(std::clamp(c, -1., 1.)),
                                     std::sin(seed[2] - alpha));
  Q q = seed;
  q[0] = w.y() - m.upper.y();
  q[1] = std::atan2(w.x(), w.z()) - std::atan2(b * std::sin(gamma), a + b * c) -
         alpha;
  q[2] = gamma + alpha;
  q[3] = p - q[1] - q[2];
  q[4] = goal.roll;
  for (int i = 1; i <= 3; i++)
    q[i] += 2 * M_PI * std::round((seed[i] - q[i]) / (2 * M_PI));
  if (!q.allFinite() || (q.array() < m.low.array() - 1e-9).any() ||
      (q.array() > m.high.array() + 1e-9).any())
    return {};
  return q.cwiseMax(m.low).cwiseMin(m.high);
}
Transform origin(const urdf::Pose &o) {
  auto r = o.rotation;
  return Eigen::Translation3d(o.position.x, o.position.y, o.position.z) *
         Eigen::Quaterniond(r.w, r.x, r.y, r.z);
}
// Follow the URDF tree independently of the analytical FK, including mimic
// jaws.
Frames Kinematics::linkTransforms(const Q &q, const Chassis &chassis) const {
  Frames frames;
  auto visit = [&](auto &&self, const urdf::Link &parent,
                   const Transform &frame) -> void {
    frames.emplace(parent.name, frame);
    for (auto &child : parent.child_links) {
      const auto &j = *child->parent_joint;
      Transform t = frame * origin(j.parent_to_joint_origin_transform);
      if (j.type != urdf::Joint::FIXED) {
        auto angle = [&](const std::string &name) {
          if (name.size() == 2 && name[0] == 'J' && name[1] >= '1' &&
              name[1] <= '6')
            return q[name[1] - '1'];
          auto it = chassis.find(name);
          return it == chassis.end() ? 0. : it->second;
        };
        double v = angle(j.name);
        if (j.mimic && !chassis.count(j.name))
          v = angle(j.mimic->joint_name) * j.mimic->multiplier +
              j.mimic->offset;
        Vec axis(j.axis.x, j.axis.y, j.axis.z);
        if (j.type == urdf::Joint::PRISMATIC)
          t.translate(v * axis);
        else
          t.rotate(Eigen::AngleAxisd(v, axis));
      }
      self(self, *child, t);
    }
  };
  visit(visit, *m.tree->getRoot(), Transform::Identity());
  return frames;
}
} // namespace mr2::arm
