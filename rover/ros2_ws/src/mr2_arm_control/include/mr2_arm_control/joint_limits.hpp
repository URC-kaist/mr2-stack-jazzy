#pragma once
#include "arm_model.hpp"
namespace mr2::arm {
class JointLimits {
  ArmModel m;
  static double computeVelocityScale(const Q &v, const Q &bound);

public:
  explicit JointLimits(const ArmModel &model) : m(model) {}
  bool valid(const Q &q) const;
  Q limit(const Q &q, const Q &previous, Q requested, double dt,
          bool cartesian) const;
};
} // namespace mr2::arm
