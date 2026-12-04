// Local Judge only. Sample the contact solver after physics, on Gazebo's update thread.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <map>
#include <string>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/Collision.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>

namespace gazebo {
namespace {
bool IsFoot(const std::string &name) {
  for (const char *prefix : {"go1::FL_foot::", "go1::FR_foot::",
                             "go1::RL_foot::", "go1::RR_foot::"}) {
    if (name.rfind(prefix, 0) == 0) return true;
  }
  return false;
}

bool IsFloor(const std::string &name) {
  return name.rfind("ground_plane::", 0) == 0 || name.rfind("floor::", 0) == 0;
}
}  // namespace

class T5ContactObserver : public WorldPlugin {
 public:
  void Load(physics::WorldPtr world, sdf::ElementPtr params) override {
    world_ = world;
    manager_ = world_->Physics()->GetContactManager();
    const auto path = params->HasElement("output") ? params->Get<std::string>("output")
                                                    : "/tmp/t5-contact-steps.tsv";
    log_.open(path, std::ios::trunc);
    if (!log_) {
      gzerr << "Cannot open contact journal " << path << std::endl;
      return;
    }
    // Request solver feedback for all pairs even without transport subscribers.
    manager_->SetNeverDropContacts(true);
    log_ << "t5-contacts-v1\t" << world_->Name() << '\t'
         << std::llround(1e9 * world_->Physics()->GetMaxStepSize()) << std::endl;
    log_ << std::setprecision(17);
    update_ = event::Events::ConnectWorldUpdateEnd([this] { Record(); });
  }

 private:
  void Record() {
    const auto now = world_->SimTime();
    const auto stamp = int64_t{now.sec} * 1000000000 + now.nsec;
    bool valid = manager_->NeverDropContacts();
    unsigned int feedback = 0;
    std::map<std::pair<std::string, std::string>, double> forces;
    for (unsigned int i = 0; i < manager_->GetContactCount(); ++i) {
      const auto *c = manager_->GetContact(i);
      if (!c || !c->collision1 || !c->collision2 || c->time != now ||
          c->count <= 0 || c->count > MAX_CONTACT_JOINTS) {
        valid = false;
        continue;
      }
      const auto first = c->collision1->GetScopedName();
      const auto second = c->collision2->GetScopedName();
      const bool robotFirst = first.rfind("go1::", 0) == 0;
      const bool robotSecond = second.rfind("go1::", 0) == 0;
      if (robotFirst == robotSecond) continue;

      double force = 0;
      for (int p = 0; p < c->count; ++p) {
        const auto &w = c->wrench[p];
        force += (robotFirst ? w.body1Force : w.body2Force).Length();
      }
      if (!std::isfinite(force)) {
        valid = false;
        continue;
      }
      if (force > 0) ++feedback;
      if (IsFoot(robotFirst ? first : second) && IsFloor(robotFirst ? second : first)) continue;
      forces[std::minmax(first, second)] += force;
    }
    log_ << stamp << '\t' << (valid ? static_cast<int>(feedback) : -1);
    for (const auto &entry : forces)
      log_ << '\t' << entry.first.first << '\t' << entry.first.second << '\t' << entry.second;
    log_ << '\n';
    if (++rows_ % 16 == 0) log_.flush();
  }

  physics::WorldPtr world_;
  physics::ContactManager *manager_ = nullptr;
  std::ofstream log_;
  unsigned int rows_ = 0;
  event::ConnectionPtr update_;
};
GZ_REGISTER_WORLD_PLUGIN(T5ContactObserver)
}  // namespace gazebo
