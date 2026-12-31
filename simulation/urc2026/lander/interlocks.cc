// Gazebo Harmonic. Limit the driven joint in the physics engine itself,
// including during contact with a manipulator or an externally applied effort.
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <vector>
#include <string>
#include <stdexcept>
using namespace gz::sim;

class LanderInterlocks final : public System, public ISystemConfigure, public ISystemPreUpdate {
    struct Pair {
        Joint gate, driven;
        double threshold, travel, gateTravel;
        int last = -1, held = -1;
    };
    std::vector<Pair> pairs;
 public:
    void Configure(const Entity &id, const std::shared_ptr<const sdf::Element> &,
                   EntityComponentManager &ecm, EventManager &) override {
        const Model model(id);
        auto joint = [&](std::string name) {
            Joint j(model.JointByName(ecm, name));
            if (!j.Valid(ecm)) throw std::runtime_error("Missing joint " + name);
            j.EnablePositionCheck(ecm);
            return j;
        };
        if (model.JointByName(ecm, "cache_lock") != kNullEntity) {
            pairs.push_back({joint("cache_lock"),joint("cache_lid"),GZ_DTOR(88),GZ_DTOR(210),GZ_DTOR(90)});
            return;
        }
        pairs.push_back({joint("latch"),joint("hatch"),GZ_DTOR(60),GZ_DTOR(105),GZ_DTOR(75)});
        for (int n = 1; n <= 7; ++n) {
            const auto i = std::to_string(n);
            pairs.push_back({joint("cover_"+i),joint("switch_"+i),GZ_DTOR(70),GZ_DTOR(50),GZ_DTOR(108)});
        }
    }
    void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
        if (info.paused) return;
        for (auto &p: pairs) {
            auto gate = p.gate.Position(ecm), driven = p.driven.Position(ecm);
            if (!gate || gate->empty() || !driven || driven->empty()) continue;
            // Returning the lever while open must not slam the hatch shut.
            // Closing a guard first requires its toggle to be off.
            const bool held = p.last == 1 && (*driven)[0] > 0.008;
            const bool open = (*gate)[0] >= p.threshold || held;
            if (p.held != held) {
                p.gate.SetPositionLimits(ecm,{{held ? p.threshold : 0.,p.gateTravel}});
                p.held = held;
            }
            if (p.last != open) {
                p.driven.SetPositionLimits(ecm,{{0.,open ? p.travel : 0.0001}});
                p.last = open;
            }
        }
    }
};
GZ_ADD_PLUGIN(LanderInterlocks, System, ISystemConfigure, ISystemPreUpdate)
