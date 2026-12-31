#include "mr2_arm_control/collision_checker.hpp"
#include <fcl/geometry/shape/box.h>
#include <fcl/geometry/shape/cylinder.h>
#include <fcl/narrowphase/collision.h>
#include <fcl/narrowphase/distance.h>
namespace mr2::arm {
namespace {
constexpr double margin = .002;
struct Shape {
  std::string link, part;
  Transform local;
  Vec half;
  std::shared_ptr<fcl::CollisionGeometryd> geometry;
};
struct WorldShape {
  Transform t;
  Vec half;
};
using Hits = std::map<std::size_t, double>;
bool attached(const std::string &a, const std::string &b) {
  // Intended bearing contacts, fixed interfaces and jaw guides only.
  return (a == "arm_carriage" && (b == "arm_rail" || b == "arm_base_link")) ||
         (a == "arm_base_link" && b == "link1") ||
         (a == "link1" && b == "link2") ||
         (a == "link2" && b == "wrist_pitch_link") ||
         (a == "wrist_pitch_link" && b == "gripper_link") ||
         (a == "gripper_link" && (b == "left_finger" || b == "right_finger"));
}
} // namespace
struct CollisionChecker::Impl {
  Kinematics fk;
  std::vector<Shape> bodies;
  std::vector<std::pair<size_t, size_t>> pairs;
  explicit Impl(const ArmModel &m) : fk(m) {
    for (auto &[name, link] : m.tree->links_) {
      for (auto &col : link->collision_array) {
        Shape s{name, col->name, origin(col->origin), {}, {}};
        if (auto box = dynamic_cast<const urdf::Box *>(col->geometry.get())) {
          auto d = box->dim;
          s.half = Vec(d.x, d.y, d.z) * .5;
          s.geometry = std::make_shared<fcl::Boxd>(d.x, d.y, d.z);
        } else if (auto cyl = dynamic_cast<const urdf::Cylinder *>(
                       col->geometry.get())) {
          s.half = Vec(cyl->radius, cyl->radius, cyl->length * .5);
          s.geometry =
              std::make_shared<fcl::Cylinderd>(cyl->radius, cyl->length);
        } else
          throw std::invalid_argument("Unsupported collision geometry on " +
                                      name);
        if (!s.half.allFinite() || s.half.minCoeff() <= 0)
          throw std::invalid_argument("Invalid geometry");
        bodies.push_back(s);
      }
    }
    auto moving = [&](std::string link) {
      while (link != "base_link") {
        if (link == "arm_carriage")
          return true;
        link = m.tree->getLink(link)->parent_joint->parent_link_name;
      }
      return false;
    };
    for (size_t i = 0; i < bodies.size(); i++)
      for (size_t j = 0; j < i; j++) {
        const auto &a = bodies[i].link;
        const auto &b = bodies[j].link;
        if (a != b && (moving(a) || moving(b)) && !attached(a, b) &&
            !attached(b, a))
          pairs.emplace_back(i, j);
      }
  }
  Hits sample(const Q &q, const Chassis &c) const {
    auto frames = fk.linkTransforms(q, c);
    std::vector<WorldShape> world;
    world.reserve(bodies.size());
    for (auto &body : bodies) {
      Transform t = frames.at(body.link) * body.local;
      world.push_back({t, t.linear().cwiseAbs() * body.half});
    }
    Hits hits;
    for (size_t k = 0; k < pairs.size(); k++) {
      auto [i, j] = pairs[k];
      const auto &a = world[i];
      const auto &b = world[j];
      if (((a.t.translation() - b.t.translation()).cwiseAbs() - a.half - b.half)
              .maxCoeff() > margin)
        continue;
      auto A = bodies[i].geometry.get();
      auto B = bodies[j].geometry.get();
      fcl::CollisionResultd contact;
      double d;
      if (fcl::collide(A, a.t, B, b.t, fcl::CollisionRequestd(1, true),
                       contact))
        d = -std::abs(contact.getContact(0).penetration_depth);
      else {
        fcl::DistanceResultd dist;
        d = fcl::distance(A, a.t, B, b.t, fcl::DistanceRequestd(), dist);
      }
      // Opposing slides have only 0.60 mm clearance at J6=0. Their
      // separation is monotone in J6, so keep a smaller positive margin.
      bool slides =
          (bodies[i].part == "right_slider" && bodies[j].part == "left_slider");
      if (!std::isfinite(d) || d < (slides ? .0003 : margin))
        hits[k] = d;
    }
    return hits;
  }
  ContactResult failure(size_t k, double d) const {
    auto [i, j] = pairs[k];
    return {false, bodies[i].link, bodies[j].link, d};
  }
};
CollisionChecker::CollisionChecker(const ArmModel &m)
    : impl(std::make_shared<Impl>(m)) {}
ContactResult CollisionChecker::checkCollision(const Q &q,
                                               const Chassis &c) const {
  if (!q.allFinite())
    return {false, "invalid", "", 0};
  const auto hits = impl->sample(q, c);
  if (hits.empty())
    return {};
  return impl->failure(hits.begin()->first, hits.begin()->second);
}
ContactResult CollisionChecker::checkMotion(const Q &from, const Q &to,
                                            const Chassis &c) const {
  if (!from.allFinite() || !to.allFinite())
    return {false, "invalid", "", 0};
  auto prev = impl->sample(from, c);
  // Conservative travel estimate in metres for each axis of this linkage.
  Q reach;
  reach << 1, 1.6, 1., .45, .18, .04;
  double travel = (to - from).cwiseAbs().dot(reach);
  if (travel > 16)
    return {false, "invalid", "", 0};
  const int count = std::max(1, int(std::ceil(travel / .0015)));
  for (int i = 1; i <= count; i++) {
    auto current = impl->sample(from + (to - from) * (double(i) / count), c);
    // Allow an existing close pair to separate, never introduce a new pair.
    for (auto [key, d] : current) {
      auto old = prev.find(key);
      if (old == prev.end() || !std::isfinite(d) || !(d > old->second + 1e-10))
        return impl->failure(key, d);
    }
    prev = std::move(current);
  }
  return {};
}
} // namespace mr2::arm
