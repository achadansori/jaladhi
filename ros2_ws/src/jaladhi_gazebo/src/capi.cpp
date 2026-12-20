// C interface of the vessel physics and the traffic, so that Python can run them without Gazebo
// (ctypes, see analysis/simulation.py).
#include <cstdio>
#include <jaladhi/dynamics.hpp>
#include <jaladhi/traffic.hpp>

using namespace jaladhi;

struct Sim
{
  Vessel vessel;
  Sea sea;
  State state;
  double t = 0;
};

extern "C" {

Sim * jal_new(const char *dir)
{
  try {
    auto *s = new Sim;
    s->vessel.load(dir);
    s->state.p = s->vessel.cg;
    return s;
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    return nullptr;
  }
}

void jal_free(Sim *s) {delete s;}

/// waves: n rows of amplitude, omega, direction, phase
void jal_sea(
  Sim *s, int n, const double *waves, const double *current, const double *wind, double gust)
{
  s->sea = Sea();
  for (int i = 0; i < n; ++i) {
    s->sea.add(waves[4 * i], waves[4 * i + 1], waves[4 * i + 2], waves[4 * i + 3]);
  }
  s->sea.current = V3(current[0], current[1], 0);
  s->sea.wind = V3(wind[0], wind[1], 0);
  s->sea.gust = gust;
}

/// x: position of the CAD origin (3), quaternion w x y z (4), velocity (3), body rates (3)
void jal_set(Sim *s, double t, const double *x)
{
  s->t = t;
  s->state.q = Eigen::Quaterniond(x[3], x[4], x[5], x[6]).normalized();
  s->state.p = V3(x[0], x[1], x[2]) + s->state.q * s->vessel.cg;
  s->state.v = V3(x[7], x[8], x[9]);
  s->state.w = V3(x[10], x[11], x[12]);
}

void jal_soc(Sim *s, double soc) {s->vessel.battery.used = (1 - soc) * s->vessel.battery.capacity;}

/// 0 dragSway 1 advanceLimit 2 dragHeave 3 mass 4 cg_z
void jal_tune(Sim *s, int what, double value)
{
  auto & v = s->vessel;
  double *p[] = {&v.dragSway, &v.advanceLimit, &v.dragHeave, &v.mass, &v.cg.z()};
  *p[what] = value;
}

/// Runs n steps with constant PWM and returns 34 numbers.
void jal_run(Sim *s, double dt, int n, const double *pwm, double *out)
{
  const std::array<double, 4> command{pwm[0], pwm[1], pwm[2], pwm[3]};
  for (int i = 0; i < n; ++i, s->t += dt) {
    s->vessel.advance(s->state, s->sea, s->t, dt, command);
  }
  const auto & v = s->vessel;
  const V3 o = v.keel(s->state);
  const auto & q = s->state.q;
  const auto & p = s->state;
  const double a[34] = {
    o.x(), o.y(), o.z(),
    q.w(), q.x(), q.y(), q.z(),
    p.v.x(), p.v.y(), p.v.z(),
    p.w.x(), p.w.y(), p.w.z(),
    v.accWorld.x(), v.accWorld.y(), v.accWorld.z(),
    v.speedThroughWater, v.volt, v.battery.soc(), v.wet,
    v.thrust[0], v.thrust[1], v.thrust[2], v.thrust[3],
    v.ampere[0], v.ampere[1], v.ampere[2], v.ampere[3],
    v.immersion[0], v.immersion[1], v.immersion[2], v.immersion[3],
    s->t, 0};
  std::copy(a, a + 34, out);
}

/// Surface elevation at n points (x, y pairs)
void jal_eta(Sim *s, double t, int n, const double *xy, double *out)
{
  for (int i = 0; i < n; ++i) {
    out[i] = s->sea.at(xy[2 * i], xy[2 * i + 1], t).eta;
  }
}

std::vector<Craft> * jal_traffic(const char *path)
{
  try {
    return new std::vector<Craft>(loadTraffic(path));
  } catch (const std::exception & e) {
    std::fprintf(stderr, "%s\n", e.what());
    return nullptr;
  }
}

void jal_traffic_free(std::vector<Craft> *c) {delete c;}

int jal_traffic_count(std::vector<Craft> *c) {return static_cast<int>(c->size());}

/// Moves all craft on; out gets x, y, yaw, speed, length, beam for each.
void jal_traffic_run(std::vector<Craft> *c, double t, double dt, int n, double *out)
{
  for (int i = 0; i < n; ++i) {
    for (auto & q : *c) {
      q.advance(t + i * dt, dt);
    }
  }
  for (const auto & q : *c) {
    const double a[6] = {q.x, q.y, q.yaw, q.speed, q.length, q.beam};
    out = std::copy(a, a + 6, out);
  }
}

}  // extern C
