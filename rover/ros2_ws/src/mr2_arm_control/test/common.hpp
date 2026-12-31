#pragma once
#include "mr2_arm_control/arm_model.hpp"
#include <fstream>
#include <gtest/gtest.h>
using namespace mr2::arm;
inline std::string readFile(const char *path) {
  std::ifstream f(path);
  return std::string(std::istreambuf_iterator<char>(f), {});
}
inline ArmModel robot() {
  return ArmModel::load(readFile(MODEL_XML), readFile(MODEL_CONFIG));
}
inline Q initial() {
  Q q = Q::Zero();
  q[2] = M_PI / 2;
  return q;
}
