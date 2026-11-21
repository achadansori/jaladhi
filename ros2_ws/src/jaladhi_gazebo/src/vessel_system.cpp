// Gazebo model plugin of Jaladhi: runs the physics of dynamics.hpp on the link and publishes what
// the vessel would measure. All messages are gz.msgs.Float_V.
//
// Subscribes
//   /jaladhi/pwm        four PWM values in microseconds; without a message for 1 s all motors
//                       stop, as the ESC does when its signal is lost
// Publishes
//   /jaladhi/daya       thruster battery V, A, state of charge, then rpm of the four T200
//   /jaladhi/sonar      distance from the Ping2 to the seabed m, confidence %
//   /jaladhi/angin      apparent wind as the mast sensors see it: speed m/s, direction it comes
//                       from in degrees from the bow, clockwise
//   /jaladhi/kebenaran  true state, only for judging the result: t x y z roll pitch yaw
//                       vx vy vz p q r depth
#include <gz/msgs/float_v.pb.h>

#include <gz/plugin/Register.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/transport/Node.hh>
#include <jaladhi/dynamics.hpp>
#include <memory>
#include <mutex>

namespace jaladhi
{

/// Seabed from the GEBCO 2020 grid: rows of x, y, z in the local frame on a regular grid.
class Seabed {
public:
  void load(const std::string & path)
  {
    for (const auto & r : readCsv(path)) {
      if (xs_.empty() || r[0] > xs_.back()) {xs_.push_back(r[0]);}
      if (ys_.empty() || r[1] > ys_.back()) {ys_.push_back(r[1]);}
      z_.push_back(r[2]);
    }
    if (z_.size() != xs_.size() * ys_.size()) {
      throw std::runtime_error("jaladhi: seabed is not a grid");
    }
  }
  double at(double x, double y) const
  {
    if (z_.empty()) {return -30;}
    const auto find = [](const std::vector<double> & a, double v, size_t & i) {
        i = 1;
        while (i + 1 < a.size() && v > a[i]) {++i;}
        return clamp((v - a[i - 1]) / (a[i] - a[i - 1]), 0, 1);
      };
    size_t i, j;
    const double f = find(xs_, x, i), g = find(ys_, y, j);
    const auto v = [&](size_t a, size_t b) {return z_[b * xs_.size() + a];};
    return (v(i - 1, j - 1) * (1 - f) + v(i, j - 1) * f) * (1 - g) +
      (v(i - 1, j) * (1 - f) + v(i, j) * f) * g;
  }

private:
  std::vector<double> xs_, ys_, z_;
};

class VesselSystem : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate {
public:
  void Configure(
    const gz::sim::Entity & entity, const std::shared_ptr<const sdf::Element> & sdf,
    gz::sim::EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    try {
      vessel_.load(sdf->Get<std::string>("data"));
      sea_ = Sea::load(sdf->Get<std::string>("sea"));
      if (sdf->HasElement("seabed")) {seabed_.load(sdf->Get<std::string>("seabed"));}
      const double charge = sdf->Get<double>("state_of_charge", 1.0).first;
      vessel_.battery.used = (1 - charge) * vessel_.battery.capacity;
      sonar_ = V3(-0.12, -0.35, -0.031);
      wind_ = V3(vessel_.windX, 0, 1.02);
      if (sdf->HasElement("sonar")) {sonar_ = vec(sdf->Get<gz::math::Vector3d>("sonar"));}
      if (sdf->HasElement("anemometer")) {wind_ = vec(sdf->Get<gz::math::Vector3d>("anemometer"));}
    } catch (const std::exception & e) {
      gzerr << e.what() << std::endl;
      return;
    }
    link_ = gz::sim::Link(gz::sim::Model(entity).LinkByName(ecm, "base_link"));
    link_.EnableVelocityChecks(ecm, true);
    node_.Subscribe("/jaladhi/pwm", &VesselSystem::onPwm, this);
    power_ = node_.Advertise<gz::msgs::Float_V>("/jaladhi/daya");
    depth_ = node_.Advertise<gz::msgs::Float_V>("/jaladhi/sonar");
    air_ = node_.Advertise<gz::msgs::Float_V>("/jaladhi/angin");
    truth_ = node_.Advertise<gz::msgs::Float_V>("/jaladhi/kebenaran");
    ready_ = true;
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, gz::sim::EntityComponentManager & ecm) override
  {
    if (!ready_ || info.paused) {return;}
    const auto pose = link_.WorldInertialPose(ecm), origin = link_.WorldPose(ecm);
    const auto v = link_.WorldLinearVelocity(ecm), w = link_.WorldAngularVelocity(ecm);
    if (!pose || !origin || !v || !w) {return;}
    const double t = std::chrono::duration<double>(info.simTime).count();
    const double dt = std::chrono::duration<double>(info.dt).count();
    State s;
    const auto & turn = origin->Rot();
    s.q = Eigen::Quaterniond(turn.W(), turn.X(), turn.Y(), turn.Z());
    s.p = vec(pose->Pos());
    const V3 arm = s.p - vec(origin->Pos()), wWorld = vec(*w);
    s.w = s.q.conjugate() * wWorld;
    s.v = vec(*v) + wWorld.cross(arm);
    std::array<double, 4> pwm;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (fresh_) {
        lastPwm_ = t;
        fresh_ = false;
      }
      if (t - lastPwm_ > 1.0) {pwm_.fill(1500);}
      pwm = pwm_;
    }
    vessel_.step(s, sea_, t, dt, pwm);
    // Gazebo takes the wrench at the link origin
    const V3 torque = vessel_.moment + arm.cross(vessel_.force);
    link_.AddWorldWrench(
      ecm, gz::math::Vector3d(vessel_.force.x(), vessel_.force.y(), vessel_.force.z()),
      gz::math::Vector3d(torque.x(), torque.y(), torque.z()));

    if (t < next_) {return;}
    next_ = t + 0.05;
    const M3 r = s.q.toRotationMatrix();
    const V3 keel = vessel_.keel(s), tip = keel + r * sonar_;
    const auto & ampere = vessel_.ampere;
    const auto & rpm = vessel_.rpm;
    const double total = ampere[0] + ampere[1] + ampere[2] + ampere[3];
    send(power_, {vessel_.volt, total, vessel_.battery.soc(), rpm[0], rpm[1], rpm[2], rpm[3]});
    // The 25 degree beam always holds the point straight below as long as the boat leans less
    // than 12.5 degrees, and that point answers first.
    const double lean = std::acos(clamp(r(2, 2), -1, 1));
    const double wet = sea_.at(tip.x(), tip.y(), t).eta - tip.z();
    const double floor = tip.z() - seabed_.at(tip.x(), tip.y());
    const double confidence = wet > 0.01 ? (lean < 0.218 ? 100.0 : 60.0) : 0.0;
    send(depth_, {floor / std::cos(std::max(0.0, lean - 0.218)), confidence});
    const V3 blow = r.transpose() * (sea_.windAt(t) - s.v - r * s.w.cross(wind_ - vessel_.cg));
    send(air_, {blow.norm(), std::fmod(std::atan2(blow.y(), -blow.x()) * 180 / M_PI + 360, 360)});
    const auto & o = origin->Pos();
    const auto e = turn.Euler();
    send(
      truth_, {
        t, o.X(), o.Y(), o.Z(), e.X(), e.Y(), e.Z(), s.v.x(), s.v.y(), s.v.z(),
        s.w.x(), s.w.y(), s.w.z(), -seabed_.at(tip.x(), tip.y())});
  }

private:
  static V3 vec(const gz::math::Vector3d & v) {return V3(v.X(), v.Y(), v.Z());}
  static void send(gz::transport::Node::Publisher & p, std::initializer_list<double> v)
  {
    gz::msgs::Float_V m;
    for (double q : v) {m.add_data(static_cast<float>(q));}
    p.Publish(m);
  }
  void onPwm(const gz::msgs::Float_V & m)
  {
    if (m.data_size() < 4) {return;}
    std::lock_guard<std::mutex> lock(mutex_);
    for (int i = 0; i < 4; ++i) {pwm_[i] = m.data(i);}
    fresh_ = true;
  }

  Vessel vessel_;
  Sea sea_;
  Seabed seabed_;
  V3 sonar_ = V3::Zero(), wind_ = V3::Zero();
  gz::sim::Link link_;
  gz::transport::Node node_;
  gz::transport::Node::Publisher power_, depth_, air_, truth_;
  std::mutex mutex_;
  std::array<double, 4> pwm_{1500, 1500, 1500, 1500};
  double lastPwm_ = -10, next_ = 0;
  bool fresh_ = false, ready_ = false;
};

}  // namespace jaladhi

GZ_ADD_PLUGIN(
  jaladhi::VesselSystem, gz::sim::System, jaladhi::VesselSystem::ISystemConfigure,
  jaladhi::VesselSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(jaladhi::VesselSystem, "jaladhi::VesselSystem")
