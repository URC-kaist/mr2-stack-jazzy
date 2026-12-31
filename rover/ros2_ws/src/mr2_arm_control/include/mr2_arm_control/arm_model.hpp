#pragma once
#include <Eigen/Geometry>
#include <string>
#include <urdf_model/model.h>
namespace mr2::arm {
using Q =
    Eigen::Matrix<double, 6, 1>; // metres, then five radians (last is jaw)
using Vec = Eigen::Vector3d;
using Transform = Eigen::Isometry3d;
struct ArmModel {
  std::shared_ptr<const urdf::ModelInterface> tree;
  Q low, high, speed, accel;
  Vec shoulder, upper, forearm, wrist, tcp;
  static ArmModel load(const std::string &xml, const std::string &config);
};
} // namespace mr2::arm
