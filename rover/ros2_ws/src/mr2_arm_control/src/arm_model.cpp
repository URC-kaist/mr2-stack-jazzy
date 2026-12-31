#include "mr2_arm_control/arm_model.hpp"
#include <stdexcept>
#include <urdf_parser/urdf_parser.h>
#include <yaml-cpp/yaml.h>
namespace mr2::arm {
ArmModel ArmModel::load(const std::string &xml, const std::string &config) {
  ArmModel m;
  m.tree = urdf::parseURDF(xml);
  if (!m.tree)
    throw std::invalid_argument("Invalid rover URDF");
  const auto cfg = YAML::Load(config);
  // Only the planar shoulder/elbow/pitch chain with a local Z roll is
  // supported.
  std::string parent = "base_link";
  auto link = [&](const std::string &name, int type = urdf::Joint::FIXED,
                  Vec axis = Vec::Zero()) {
    auto j = m.tree->getJoint(name);
    if (!j || j->parent_link_name != parent || j->type != type || j->mimic)
      throw std::invalid_argument("Unexpected joint " + name);
    parent = j->child_link_name;
    auto o = j->parent_to_joint_origin_transform;
    auto r = o.rotation;
    Vec p(o.position.x, o.position.y, o.position.z);
    if (!p.allFinite() ||
        !Eigen::Quaterniond(r.w, r.x, r.y, r.z)
             .isApprox(Eigen::Quaterniond::Identity()) ||
        (type != urdf::Joint::FIXED &&
         !Vec(j->axis.x, j->axis.y, j->axis.z).isApprox(axis)))
      throw std::invalid_argument("Unexpected transform " + name);
    return p;
  };
  m.shoulder = link("base_link_to_chassis");
  m.shoulder += link("arm_rail_mount");
  std::array<Vec, 6> offset;
  for (int i = 0; i < 6; i++) {
    auto name = "J" + std::to_string(i + 1);
    offset[i] =
        link(name, i == 0 ? urdf::Joint::PRISMATIC : urdf::Joint::REVOLUTE,
             i < 4 ? Vec::UnitY() : Vec::UnitZ());
    if (i == 0)
      m.shoulder += link("arm_base_mount");
    auto range = cfg[name].as<std::vector<double>>();
    auto l = m.tree->getJoint(name)->limits;
    if (!l || range.size() != 4 ||
        !std::all_of(range.begin(), range.end(),
                     [](double v) { return std::isfinite(v); }) ||
        !(range[0] >= l->lower && range[1] <= l->upper && range[0] < range[1] &&
          range[2] > 0 && range[2] <= l->velocity && range[3] > 0))
      throw std::invalid_argument("Invalid operating limits " + name);
    m.low[i] = range[0];
    m.high[i] = range[1];
    m.speed[i] = range[2];
    m.accel[i] = range[3];
  }
  m.shoulder += offset[0] + offset[1];
  m.upper = offset[2];
  m.forearm = offset[3];
  m.wrist = offset[4];
  parent = m.tree->getJoint("J5")->child_link_name;
  m.tcp = link("tcp_fixed");
  if (parent != "tool0" || m.forearm.head<2>().norm() > 1e-9 ||
      m.forearm.z() <= 0 || m.upper.z() <= 0)
    throw std::invalid_argument("Unsupported 2027 linkage");
  return m;
}
} // namespace mr2::arm
