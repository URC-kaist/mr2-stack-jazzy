#pragma once
#include "kinematics.hpp"
namespace mr2::arm {
struct ContactResult {
  bool safe = true;
  std::string a, b;
  double distance = 0;
};
class CollisionChecker {
  struct Impl;
  std::shared_ptr<Impl> impl;

public:
  explicit CollisionChecker(const ArmModel &m);
  ContactResult checkCollision(const Q &q, const Chassis &c = {}) const;
  ContactResult checkMotion(const Q &from, const Q &to,
                            const Chassis &c = {}) const;
};
} // namespace mr2::arm
