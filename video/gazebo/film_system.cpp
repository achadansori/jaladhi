// Gazebo world plugin for the video: at every step it puts each model, the film camera included,
// where a table says it is. The tables come from the recorded test runs (shots.py), so the
// vessels move as they did in the test and only the camera is new.
//
// Table: rows of name,t,x,y,z,roll,pitch,yaw with t rising for each name; angles without jumps of
// 360 degrees.
#include <algorithm>
#include <array>
#include <fstream>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <map>
#include <sstream>

namespace jaladhi
{

class FilmSystem : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate {
  struct Track
  {
    std::vector<double> t;
    std::vector<std::array<double, 6>> p;
    gz::sim::Entity entity = gz::sim::kNullEntity;
  };

public:
  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    std::ifstream f(sdf->Get<std::string>("tracks"));
    if (!f) {gzerr << "film: cannot read the table of tracks" << std::endl;}
    for (std::string line, q; std::getline(f, line); ) {
      std::stringstream s(line);
      std::getline(s, q, ',');
      Track & k = tracks_[q];
      std::array<double, 7> v{};
      for (double & a : v) {
        std::getline(s, q, ',');
        a = std::stod(q);
      }
      k.t.push_back(v[0]);
      k.p.push_back({v[1], v[2], v[3], v[4], v[5], v[6]});
    }
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    const double t = std::chrono::duration<double>(info.simTime).count();
    for (auto & [name, k] : tracks_) {
      if (k.entity == gz::sim::kNullEntity) {
        k.entity = ecm.EntityByComponents(
          gz::sim::components::Model(), gz::sim::components::Name(name));
      }
      if (k.entity == gz::sim::kNullEntity) {continue;}
      const size_t after = std::upper_bound(k.t.begin(), k.t.end(), t) - k.t.begin();
      const size_t j = std::clamp<size_t>(after, 1, std::max<size_t>(k.t.size() - 1, 1));
      std::array<double, 6> p = k.p[0];
      if (k.t.size() > 1) {
        const double f = std::clamp((t - k.t[j - 1]) / (k.t[j] - k.t[j - 1]), 0.0, 1.0);
        for (int i = 0; i < 6; ++i) {p[i] = k.p[j - 1][i] * (1 - f) + k.p[j][i] * f;}
      }
      ecm.SetComponentData<gz::sim::components::Pose>(
        k.entity, gz::math::Pose3d(p[0], p[1], p[2], p[3], p[4], p[5]));
      ecm.SetChanged(
        k.entity, gz::sim::components::Pose::typeId, gz::sim::ComponentState::PeriodicChange);
    }
  }

private:
  std::map<std::string, Track> tracks_;
};

}  // namespace jaladhi

GZ_ADD_PLUGIN(
  jaladhi::FilmSystem, gz::sim::System, jaladhi::FilmSystem::ISystemConfigure,
  jaladhi::FilmSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(jaladhi::FilmSystem, "jaladhi::FilmSystem")
