// Physics of Jaladhi: sea, hull strips, T200 thrusters, battery, wind. Header only, needs Eigen.
//
// The Gazebo plugin (src/vessel_system.cpp), the design study (analysis/) and the Monte Carlo
// test (evaluation/fast_sim.py) all use this file, so what the study shows is what runs in Gazebo.
//
// SI units. World: x east, y north, z up, still water at z = 0. Body: x forward, y port, z up.
#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace jaladhi
{

using V3 = Eigen::Vector3d;
using M3 = Eigen::Matrix3d;
using V6 = Eigen::Matrix<double, 6, 1>;
using M6 = Eigen::Matrix<double, 6, 6>;

constexpr double kRho = 1025.0, kG = 9.81, kAir = 1.17;  // sea water and air at 28 degrees C

inline double clamp(double v, double lo, double hi) {return std::max(lo, std::min(hi, v));}

/// Rows of numbers from a CSV file; lines that start with # or a letter are skipped.
inline std::vector<std::vector<double>> readCsv(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("jaladhi: cannot read " + path);}
  std::vector<std::vector<double>> out;
  for (std::string line; std::getline(f, line); ) {
    if (line.empty() || line[0] == '#' || std::isalpha(static_cast<unsigned char>(line[0]))) {
      continue;
    }
    std::vector<double> row;
    std::stringstream s(line);
    for (std::string v; std::getline(s, v, ','); ) {
      row.push_back(std::stod(v));
    }
    out.push_back(row);
  }
  return out;
}

/// key,value lines.
inline std::map<std::string, double> readKeys(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("jaladhi: cannot read " + path);}
  std::map<std::string, double> out;
  for (std::string line; std::getline(f, line); ) {
    const auto c = line.find(',');
    if (line.empty() || line[0] == '#' || c == std::string::npos) {continue;}
    out[line.substr(0, c)] = std::stod(line.substr(c + 1));
  }
  return out;
}

/// One long-crested wave in deep water.
struct Wave
{
  double a;  // amplitude
  double w;  // angular frequency
  double c, s;  // cosine and sine of the direction
  double phase;
  double k;  // wave number
};

/// Water at a point: elevation, slopes, and orbital velocity and acceleration.
struct Water
{
  double eta = 0, sx = 0, sy = 0;
  V3 vel = V3::Zero(), acc = V3::Zero();
};

class Sea {
public:
  std::vector<Wave> waves;
  V3 current = V3::Zero(), wind = V3::Zero();  // m/s, towards
  double gust = 0.0;  // standard deviation of the gusts / mean wind speed

  void add(double amplitude, double omega, double direction, double phase)
  {
    const double number = omega * omega / kG;
    waves.push_back({amplitude, omega, std::cos(direction), std::sin(direction), phase, number});
  }

  /// Four lines of keys (current_x, current_y, wind_x, wind_y, gust) are optional; every wave is
  /// amplitude,omega,direction,phase.
  static Sea load(const std::string & path)
  {
    Sea sea;
    std::ifstream f(path);
    if (!f) {throw std::runtime_error("jaladhi: cannot read " + path);}
    for (std::string line; std::getline(f, line); ) {
      if (line.empty() || line[0] == '#') {continue;}
      std::vector<std::string> v;
      std::stringstream s(line);
      for (std::string q; std::getline(s, q, ','); ) {v.push_back(q);}
      if (v[0] == "current") {
        sea.current = V3(std::stod(v[1]), std::stod(v[2]), 0);
      } else if (v[0] == "wind") {
        sea.wind = V3(std::stod(v[1]), std::stod(v[2]), 0);
        sea.gust = std::stod(v[3]);
      } else if (v[0] == "wave") {
        sea.add(std::stod(v[1]), std::stod(v[2]), std::stod(v[3]), std::stod(v[4]));
      }
    }
    return sea;
  }

  /// depth > 0 gives the motion below the surface, which fades with exp(-k depth).
  Water at(double x, double y, double t, double depth = 0) const
  {
    Water q;
    for (const auto & w : waves) {
      const double p = w.k * (w.c * x + w.s * y) - w.w * t + w.phase;
      put(q, w, w.a * std::exp(-w.k * depth), std::cos(p), std::sin(p));
    }
    return q;
  }

  /// The same along a straight line of n points with spacing d; one sine per wave instead of one
  /// per point.
  void line(
    const V3 & p0, const V3 & d, int n, double t, double depth,
    std::vector<Water> & out) const
  {
    out.assign(n, Water());
    for (const auto & w : waves) {
      const double p = w.k * (w.c * p0.x() + w.s * p0.y()) - w.w * t + w.phase;
      const double dp = w.k * (w.c * d.x() + w.s * d.y());
      const double a = w.a * std::exp(-w.k * depth);
      const double cd = std::cos(dp), sd = std::sin(dp);
      double co = std::cos(p), si = std::sin(p);
      for (int i = 0; i < n; ++i) {
        put(out[i], w, a, co, si);
        const double q = co * cd - si * sd;
        si = si * cd + co * sd;
        co = q;
      }
    }
  }

  /// Mean wind plus gusts: a fixed sum of slow sines, so every program sees the same wind at the
  /// same time.
  V3 windAt(double t) const
  {
    double g = 0;
    static const double f[7] = {0.041, 0.077, 0.137, 0.233, 0.379, 0.613, 0.991};
    static const double phase[7] = {0.3, 2.1, 4.4, 1.2, 5.6, 3.3, 0.9};
    for (int i = 0; i < 7; ++i) {g += std::sin(f[i] * t + phase[i]);}
    return wind * (1 + gust * g * std::sqrt(2.0 / 7.0));
  }

private:
  static void put(Water & q, const Wave & w, double a, double co, double si)
  {
    q.eta += a * co;
    q.sx -= a * w.k * w.c * si;
    q.sy -= a * w.k * w.s * si;
    q.vel += a * w.w * V3(w.c * co, w.s * co, si);
    q.acc += a * w.w * w.w * V3(w.c * si, w.s * si, -co);
  }
};

/// Static thrust, speed and current of the T200 from the measured table (Blue Robotics, 10 to 20
/// V).
class T200 {
public:
  struct Point
  {
    double rpm = 0, ampere = 0, newton = 0;
  };
  static constexpr double kPwm0 = 1100, kStep = 4;

  void load(const std::string & path)
  {
    std::map<double, std::vector<Point>> t;
    for (const auto & r : readCsv(path)) {t[r[0]].push_back({r[2], r[3], r[4]});}
    for (auto & q : t) {
      volt_.push_back(q.first);
      table_.push_back(q.second);
    }
    if (volt_.size() < 2) {throw std::runtime_error("jaladhi: T200 table is empty");}
  }

  Point at(double pwm, double volt) const
  {
    volt = clamp(volt, volt_.front(), volt_.back());
    size_t i = 1;
    while (i + 1 < volt_.size() && volt > volt_[i]) {++i;}
    const double f = (volt - volt_[i - 1]) / (volt_[i] - volt_[i - 1]);
    const Point a = along(table_[i - 1], pwm), b = along(table_[i], pwm);
    return between(a, b, f);
  }

private:
  static Point along(const std::vector<Point> & t, double pwm)
  {
    const double q = clamp((pwm - kPwm0) / kStep, 0, static_cast<double>(t.size()) - 1.001);
    const size_t i = static_cast<size_t>(q);
    return between(t[i], t[i + 1], q - i);
  }
  static Point between(const Point & a, const Point & b, double f)
  {
    return {
      a.rpm + f * (b.rpm - a.rpm),
      a.ampere + f * (b.ampere - a.ampere),
      a.newton + f * (b.newton - a.newton)};
  }
  std::vector<double> volt_;
  std::vector<std::vector<Point>> table_;
};

/// Lithium-ion pack of 4 cells in series: open circuit voltage from the state of charge minus the
/// drop in the internal resistance.
struct Battery
{
  double capacity = 72.0, resistance = 0.0065, used = 0.0;  // Ah, ohm, Ah
  double soc() const {return clamp(1 - used / capacity, 0, 1);}
  double ocv() const
  {
    static const double v[11] = {3.00, 3.36, 3.50, 3.59, 3.65, 3.72, 3.80, 3.88, 3.96, 4.05, 4.17};
    const double q = soc() * 9.999;
    const int i = static_cast<int>(q);
    return 4 * (v[i] + (q - i) * (v[i + 1] - v[i]));
  }
  double volt(double ampere) const {return ocv() - ampere * resistance;}
};

/// Fixed skeg under the stern: lift of a plate with a small aspect ratio, and its drag when it is
/// pushed sideways.
struct Fin
{
  V3 at;
  double area, slope;
};

/// Section of a demihull in the axes of the CAD: from midship, its centre plane and the keel line.
struct Strip
{
  double x, keel, chineY, chineZ, deckY, deckZ;
};

struct State
{
  V3 p = V3::Zero();  // centre of gravity in the world
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();  // body to world
  V3 v = V3::Zero();  // velocity of the centre of gravity in the world
  V3 w = V3::Zero();  // angular velocity in body axes
};

class Vessel {
public:
  static constexpr int kThrusters = 4;
  // from data/vessel.csv
  double mass = 0, spacing = 0, dx = 0, meanDepth = 0.07;
  V3 cg = V3::Zero();
  M3 inertia = M3::Identity();
  std::vector<Strip> strips;
  std::vector<Fin> fins;
  std::array<V3, kThrusters> at, axis;
  double areaFront = 0, areaSide = 0, windZ = 0, windX = 0;
  // (k): estimates, not from a datasheet
  double advanceLimit = 0.85;  // advance ratio at which a T200 gives no thrust
  double motorLag = 0.12;  // s
  double dragSway = 1.0, dragHeave = 1.0;
  double dragStrut = 0.6, strutArea = 0.0113, dragWind = 0.95;
  double a11 = 0.06, omegaHeave = 8.5;
  T200 t200;
  Battery battery;
  // results of the last step, for sensors, logs and the display
  std::array<double, kThrusters> thrust{}, rpm{}, ampere{}, immersion{};
  std::array<double, kThrusters> level{};  // filtered PWM offset from 1500
  double volt = 16.0, speedThroughWater = 0, wet = 0;
  V3 force = V3::Zero(), moment = V3::Zero(), accWorld = V3::Zero(), accAngular = V3::Zero();
  // speed, N for the two hulls together at the design draught
  std::vector<std::pair<double, double>> resistance;

  void load(const std::string & dir)
  {
    auto k = readKeys(dir + "/vessel.csv");
    const auto get = [&](const std::string & n) {
        if (!k.count(n)) {throw std::runtime_error("jaladhi: vessel.csv has no " + n);}
        return k[n];
      };
    mass = get("mass");
    cg = V3(get("cg_x"), get("cg_y"), get("cg_z"));
    inertia << get("ixx"), get("ixy"), get("ixz"),
      get("ixy"), get("iyy"), get("iyz"),
      get("ixz"), get("iyz"), get("izz");
    spacing = get("spacing");
    areaFront = get("wind_area_front");
    areaSide = get("wind_area_side");
    windZ = get("wind_z");
    windX = get("wind_x");
    for (int i = 0; i < kThrusters; ++i) {
      const std::string n = "thruster" + std::to_string(i + 1) + "_";
      at[i] = V3(get(n + "x"), get(n + "y"), get(n + "z"));
      axis[i] = V3(std::cos(get(n + "yaw")), std::sin(get(n + "yaw")), 0);
    }
    fins.clear();
    for (int i = 1; k.count("skeg" + std::to_string(i) + "_x"); ++i) {
      const std::string n = "skeg" + std::to_string(i) + "_";
      const V3 place(get(n + "x"), get(n + "y"), get(n + "z"));
      fins.push_back({place, get(n + "area"), get(n + "slope")});
    }
    battery.capacity = get("battery_ah");
    battery.resistance = get("battery_ohm");
    strips.clear();
    for (const auto & r : readCsv(dir + "/hull.csv")) {
      strips.push_back({r[0], r[1], r[2], r[3], r[4], r[5]});
    }
    dx = strips[1].x - strips[0].x;
    fore_ = 0;  // strips ahead of the deepest part of the keel
    for (size_t i = 0; i < strips.size(); ++i) {
      if (strips[i].keel < 1e-3) {
        fore_ = static_cast<int>(i);
      }
    }
    resistance.clear();
    for (const auto & r : readCsv(dir + "/resistance.csv")) {resistance.push_back({r[0], r[1]});}
    t200.load(dir + "/t200.csv");
  }

  /// Origin of the CAD frame (midship, centre line, keel) for a given state.
  V3 keel(const State & s) const {return s.p - s.q * cg;}

  /// Accelerations from all forces including weight. pwm in microseconds (1100 to 1900). Also
  /// moves the motors and the battery on by dt.
  void step(
    const State & s, const Sea & sea, double t, double dt,
    const std::array<double, kThrusters> & pwm)
  {
    const M3 r = s.q.toRotationMatrix(), rt = r.transpose();
    const int n = static_cast<int>(strips.size());
    V3 f = rt * V3(0, 0, -mass * kG), m = V3::Zero();
    M6 a = M6::Zero();
    a.block<3, 3>(0, 0) = M3::Identity() * mass;
    a(0, 0) += a11 * mass;
    a.block<3, 3>(3, 3) = inertia;
    double uSum = 0, wetSum = 0;
    wet = 0;

    for (int side = -1; side <= 1; side += 2) {
      const V3 first(strips[0].x - cg.x(), side * spacing / 2 - cg.y(), -cg.z());
      sea.line(s.p + r * first, r * V3(dx, 0, 0), n, t, meanDepth, water_);
      side_.assign(n, Cut());
      for (int i = 0; i < n; ++i) {
        const Water & wa = water_[i];
        // keel line under this strip, body axes from the centre of gravity
        const V3 b(first.x() + i * dx, first.y(), first.z());
        Cut & c = side_[i];
        const double h0 = (s.p + r * b).z() - wa.eta;
        const double hy = r(2, 1) - wa.sx * r(0, 1) - wa.sy * r(1, 1);
        const double hz = r(2, 2) - wa.sx * r(0, 2) - wa.sy * r(1, 2);
        cut(strips[i], h0, hy, hz, c);
        if (c.area <= 0) {continue;}
        c.at = b + V3(0, c.y, c.z);
        const V3 lift = rt * V3(-wa.sx, -wa.sy, 1) * (kRho * kG * c.area * dx);
        f += lift;
        m += c.at.cross(lift);
        // hull relative to the water, body axes
        c.rel = rt * (s.v - sea.current - wa.vel) + s.w.cross(c.at);
        c.acc = rt * wa.acc;
        c.a22 = kRho * M_PI / 2 * c.depth * c.depth;
        c.a33 = kRho * M_PI / 8 * c.breadth * c.breadth * 1.1;
        uSum += c.rel.x() * c.area;
        wetSum += c.area;
        wet += c.area * dx;
      }
      // added mass, momentum left behind (gives lift, yaw and pitch damping and the Munk moment),
      // wave making and viscous damping
      for (int i = 0; i < n; ++i) {
        const Cut & c = side_[i];
        if (c.area <= 0) {continue;}
        const auto q22 = [&](int j) {
            return side_[j].area > 0 ? side_[j].a22 * side_[j].rel.y() : 0.0;
          };
        const auto q33 = [&](int j) {
            return side_[j].area > 0 ? side_[j].a33 * side_[j].rel.z() : 0.0;
          };
        const double fore22 = i + 1 < n ? (q22(i) + q22(i + 1)) / 2 : 0;
        const double aft22 = i > 0 ? (q22(i) + q22(i - 1)) / 2 : q22(0);
        const double fore33 = i + 1 < n ? (q33(i) + q33(i + 1)) / 2 : 0;
        const double aft33 = i > 0 ? (q33(i) + q33(i - 1)) / 2 : q33(0);
        const double u = c.rel.x(), v = c.rel.y(), w = c.rel.z();
        const double kn = omegaHeave * omegaHeave / kG;
        const double half = std::min(kn * c.breadth / 2, M_PI / 2);
        const double amp = 2 * std::exp(-kn * c.depth * 0.8) * std::sin(half);
        const double b33 = kRho * kG * kG * amp * amp / (omegaHeave * omegaHeave * omegaHeave);
        // behind the deepest section the side flow has left the keel, so its momentum does not
        // come back as a force on the hull
        V3 g(0, i > fore_ ? u * (fore22 - aft22) : 0, u * (fore33 - aft33));
        g.y() -= dx * (0.5 * kRho * dragSway * c.depth * std::abs(v) * v);
        g.z() -= dx * (b33 * w + 0.5 * kRho * dragHeave * c.breadth * std::abs(w) * w);
        g += V3(0, c.a22 * c.acc.y(), c.a33 * c.acc.z()) * dx;
        f += g;
        m += c.at.cross(g);
        Eigen::Matrix<double, 2, 6> j;  // sway and heave of the strip from the motion of the body
        j << 0, 1, 0, -c.at.z(), 0, c.at.x(),
          0, 0, 1, c.at.y(), -c.at.x(), 0;
        a += j.row(0).transpose() * j.row(0) * (c.a22 * dx) +
          j.row(1).transpose() * j.row(1) * (c.a33 * dx);
      }
    }

    for (const Fin & fin : fins) {
      const V3 b = fin.at - cg, w = s.p + r * b;
      const Water q = sea.at(w.x(), w.y(), t, std::max(0.0, -w.z()));
      if (q.eta < w.z()) {continue;}
      const V3 rel = rt * (s.v - sea.current - q.vel) + s.w.cross(b);
      const double flow = fin.slope * std::abs(rel.x()) + 1.2 * std::abs(rel.y());
      const V3 g(0, -0.5 * kRho * fin.area * flow * rel.y(), 0);
      f += g;
      m += b.cross(g);
    }

    // calm-water resistance of the hulls, in proportion to how deep they are
    const double u = wetSum > 0 ? uSum / wetSum : 0, share = clamp(wet / (mass / kRho), 0, 2);
    speedThroughWater = u;
    const V3 drag(-std::copysign(calm(std::abs(u)) * share, u), 0, 0);
    f += drag;
    m += V3(0, 0, meanDepth - cg.z()).cross(drag);

    // thrusters
    double total = 0;
    for (int i = 0; i < kThrusters; ++i) {
      const V3 b = at[i] - cg, w = s.p + r * b;
      const Water q = sea.at(w.x(), w.y(), t, std::max(0.0, -w.z()));
      const V3 rel = rt * (s.v - sea.current - q.vel) + s.w.cross(b);
      immersion[i] = q.eta - w.z();
      // the Basic ESC stops the motor within 25 microseconds of 1500
      const double goal = std::abs(pwm[i] - 1500) < 25 ? 0 : clamp(pwm[i], 1100, 1900) - 1500;
      level[i] += (goal - level[i]) * clamp(dt / motorLag, 0, 1);
      const T200::Point p = t200.at(1500 + level[i], volt);
      const double nd = p.rpm / 60 * 0.076, sign = p.newton < 0 ? -1 : 1;
      const double advance =
        nd > 0.05 ? clamp(rel.dot(axis[i]) * sign / nd, -0.4, advanceLimit) : 0;
      // the propeller sucks air when it comes near the surface
      const double air = clamp(immersion[i] / 0.076, 0.12, 1.0);
      thrust[i] = p.newton * (1 - advance / advanceLimit) * air;
      rpm[i] = p.rpm;
      ampere[i] = p.ampere * (0.4 + 0.6 * air);
      total += ampere[i];
      const double strut = 0.5 * kRho * dragStrut * strutArea * (immersion[i] > 0 ? 1 : 0);
      const V3 g = axis[i] * thrust[i] - rel * rel.norm() * strut;
      f += g;
      m += b.cross(g);
    }
    battery.used += total * dt / 3600;
    volt = clamp(battery.volt(total), 10, 20);

    // wind
    const V3 air = rt * (sea.windAt(t) - s.v);
    const V3 blow = 0.5 * kAir * dragWind * air.norm() *
      V3(areaFront * air.x(), areaSide * air.y(), 0);
    f += blow;
    m += (V3(windX, 0, windZ) - cg).cross(blow);

    V6 rhs;
    rhs << f, m - s.w.cross(inertia * s.w);
    const V6 x = a.ldlt().solve(rhs);
    accWorld = r * x.head<3>();
    accAngular = x.tail<3>();
    // wrench that gives a rigid body without added mass the same acceleration, on top of weight
    // and gyroscopic moment
    force = mass * accWorld + V3(0, 0, mass * kG);
    moment = r * (inertia * accAngular + s.w.cross(inertia * s.w));
  }

  /// One step of a stand-alone simulation (semi-implicit Euler).
  void advance(
    State & s, const Sea & sea, double t, double dt,
    const std::array<double, kThrusters> & pwm)
  {
    step(s, sea, t, dt, pwm);
    s.v += accWorld * dt;
    s.w += accAngular * dt;
    s.p += s.v * dt;
    const double angle = s.w.norm() * dt;
    if (angle > 1e-12) {
      s.q = (s.q * Eigen::Quaterniond(Eigen::AngleAxisd(angle, s.w.normalized()))).normalized();
    }
  }

  double calm(double u) const
  {
    if (resistance.empty()) {return 0;}
    const auto & last = resistance.back();
    if (u >= last.first) {return last.second * u * u / (last.first * last.first);}
    size_t i = 1;
    while (i + 1 < resistance.size() && u > resistance[i].first) {++i;}
    const auto & a = resistance[i - 1], & b = resistance[i];
    return a.second + (b.second - a.second) * clamp((u - a.first) / (b.first - a.first), 0, 1);
  }

private:
  struct Cut
  {
    double area = 0, y = 0, z = 0, breadth = 0, depth = 0, a22 = 0, a33 = 0;
    V3 at = V3::Zero(), rel = V3::Zero(), acc = V3::Zero();
  };
  std::vector<Water> water_;
  std::vector<Cut> side_;
  int fore_ = 0;

  /// Part of a section that is under water; the height above the local surface is h0 + hy y + hz
  /// z.
  static void cut(const Strip & s, double h0, double hy, double hz, Cut & c)
  {
    const double py[5] = {0, s.chineY, s.deckY, -s.deckY, -s.chineY};
    const double pz[5] = {s.keel, s.chineZ, s.deckZ, s.deckZ, s.chineZ};
    double h[5], y[8], z[8], low = 0;
    int n = 0, m = 0;
    double cy[2] = {0, 0}, cz[2] = {0, 0};
    for (int i = 0; i < 5; ++i) {
      h[i] = h0 + hy * py[i] + hz * pz[i];
      low = std::min(low, h[i]);
    }
    if (low >= 0) {return;}
    for (int i = 0; i < 5; ++i) {
      const int j = (i + 1) % 5;
      if (h[i] < 0) {
        y[n] = py[i];
        z[n++] = pz[i];
      }
      if ((h[i] < 0) != (h[j] < 0)) {
        const double f = h[i] / (h[i] - h[j]);
        y[n] = py[i] + f * (py[j] - py[i]);
        z[n] = pz[i] + f * (pz[j] - pz[i]);
        if (m < 2) {
          cy[m] = y[n];
          cz[m++] = z[n];
        }
        ++n;
      }
    }
    double area = 0, sy = 0, sz = 0;
    for (int i = 0; i < n; ++i) {
      const int j = (i + 1) % n;
      const double q = y[i] * z[j] - y[j] * z[i];
      area += q;
      sy += (y[i] + y[j]) * q;
      sz += (z[i] + z[j]) * q;
    }
    if (area < 1e-9) {return;}
    c.area = area / 2;
    c.y = sy / 3 / area;
    c.z = sz / 3 / area;
    c.breadth = m == 2 ? std::hypot(cy[1] - cy[0], cz[1] - cz[0]) : 0;
    c.depth = -low;
  }
};

}  // namespace jaladhi
