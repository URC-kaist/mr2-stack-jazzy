#pragma once
#include "arm_model.hpp"
#include <map>
#include <optional>
namespace mr2::arm {
struct Pose {
  Vec xyz;
  double pitch, roll;
};
using Chassis = std::map<std::string, double>;
using Frames = std::map<std::string, Transform>;
Transform origin(const urdf::Pose &);
class Kinematics {
  ArmModel m;

public:
  explicit Kinematics(const ArmModel &model) : m(model) {}
  Pose forward(const Q &) const;
  std::optional<Q> inverse(const Pose &, const Q &seed) const;
  Frames linkTransforms(const Q &, const Chassis & = {}) const;
};
} // namespace mr2::arm
