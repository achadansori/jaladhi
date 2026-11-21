// Gazebo world plugin: moves the other vessels and the buoys along their routes and lets them
// ride on the waves.
//
// Publishes
//   /jaladhi/lalu_lintas  gz.msgs.Float_V  true positions, only for judging the result and for
//                         labels: t, then x y yaw speed length beam z roll pitch per craft
//
// There is no service on purpose: a scenario is a CSV file, so the same traffic can be repeated
// and also runs in the Monte Carlo test.
#include <gz/msgs/float_v.pb.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <jaladhi/traffic.hpp>

namespace jaladhi
{

class TrafficSystem : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate {
public:
  void Configure(
    const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    try {
      sea_ = Sea::load(sdf->Get<std::string>("sea"));
      craft_ = loadTraffic(sdf->Get<std::string>("traffic"));
    } catch (const std::exception & e) {
      gzerr << e.what() << std::endl;
    }
    entity_.assign(craft_.size(), gz::sim::kNullEntity);
    truth_ = node_.Advertise<gz::msgs::Float_V>("/jaladhi/lalu_lintas");
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    const double t = std::chrono::duration<double>(info.simTime).count();
    const double dt = info.paused ? 0 : std::chrono::duration<double>(info.dt).count();
    if (info.paused && placed_) {return;}
    for (size_t i = 0; i < craft_.size(); ++i) {
      if (entity_[i] == gz::sim::kNullEntity) {
        entity_[i] = ecm.EntityByComponents(
          gz::sim::components::Model(), gz::sim::components::Name(craft_[i].name));
      }
      if (dt > 0) {craft_[i].advance(t, dt);}
    }
    if (placed_ && t < next_) {return;}  // the picture does not need more than 50 poses per second
    next_ = t + 0.02;
    gz::msgs::Float_V m;
    m.add_data(static_cast<float>(t));
    bool all = true;
    for (size_t i = 0; i < craft_.size(); ++i) {
      Craft & c = craft_[i];
      c.ride(sea_, t);
      for (double q : {c.x, c.y, c.yaw, c.speed, c.length, c.beam, c.z, c.roll, c.pitch}) {
        m.add_data(static_cast<float>(q));
      }
      if (entity_[i] == gz::sim::kNullEntity) {
        all = false;
        continue;
      }
      ecm.SetComponentData<gz::sim::components::Pose>(
        entity_[i], gz::math::Pose3d(c.x, c.y, c.z, c.roll, c.pitch, c.yaw));
      ecm.SetChanged(
        entity_[i], gz::sim::components::Pose::typeId, gz::sim::ComponentState::PeriodicChange);
    }
    placed_ = all;
    truth_.Publish(m);
  }

private:
  Sea sea_;
  std::vector<Craft> craft_;
  std::vector<gz::sim::Entity> entity_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher truth_;
  double next_ = 0;
  bool placed_ = false;
};

}  // namespace jaladhi

GZ_ADD_PLUGIN(
  jaladhi::TrafficSystem, gz::sim::System, jaladhi::TrafficSystem::ISystemConfigure,
  jaladhi::TrafficSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(jaladhi::TrafficSystem, "jaladhi::TrafficSystem")
