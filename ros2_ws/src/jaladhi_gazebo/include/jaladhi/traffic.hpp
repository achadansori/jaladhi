// Other vessels and buoys: they follow a route and ride on the waves. Used by the Gazebo plugin
// and, through the C interface, by the Monte Carlo test.
#pragma once
#include <jaladhi/dynamics.hpp>

namespace jaladhi
{

struct Waypoint
{
  double x, y, speed;
};

struct Craft
{
  std::string name, model;
  double length = 10, beam = 3, turnRate = 0.1;  // m, m, rad/s
  double x = 0, y = 0, yaw = 0, speed = 0, start = 0;
  std::vector<Waypoint> route;  // empty: at anchor
  size_t next = 0;
  double z = 0, roll = 0, pitch = 0;  // from the waves

  void advance(double t, double dt)
  {
    if (t < start) {return;}  // still waits at its place
    if (next >= route.size()) {
      speed -= speed * std::min(1.0, dt / 4.0);
    } else {
      const Waypoint & w = route[next];
      const double dx = w.x - x, dy = w.y - y, c = std::cos(yaw), s = std::sin(yaw);
      const double course = std::atan2(dy, dx), e = std::remainder(course - yaw, 2 * M_PI);
      yaw += clamp(0.8 * e, -turnRate, turnRate) * dt;
      speed += clamp(w.speed - speed, -0.25 * dt, 0.25 * dt);
      const double far = std::hypot(dx, dy);
      const bool passed = dx * c + dy * s < 0 && far < 3 * length;
      if (far < std::max(2.0, 0.5 * length) || passed) {++next;}
    }
    x += speed * std::cos(yaw) * dt;
    y += speed * std::sin(yaw) * dt;
  }

  /// Height, roll and pitch from the surface under the hull; a long hull averages out waves
  /// shorter than itself.
  void ride(const Sea & sea, double t)
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    double sum = 0, mx = 0, my = 0, xx = 0, yy = 0;
    int n = 0;
    for (int i = -2; i <= 2; ++i) {
      for (int j = -1; j <= 1; ++j) {
        const double u = i * 0.225 * length, v = j * 0.4 * beam;
        const double e = sea.at(x + c * u - s * v, y + s * u + c * v, t, 0.1 * beam).eta;
        sum += e;
        mx += e * u;
        my += e * v;
        xx += u * u;
        yy += v * v;
        ++n;
      }
    }
    z = sum / n;
    pitch = -std::atan(mx / xx);
    roll = std::atan(my / yy);
  }
};

/// Lines of the file: craft,name,model,length,beam,turn_rate,x,y,yaw,speed,start
/// and route,name,x,y,speed
inline std::vector<Craft> loadTraffic(const std::string & path)
{
  std::ifstream f(path);
  if (!f) {throw std::runtime_error("jaladhi: cannot read " + path);}
  std::vector<Craft> out;
  for (std::string line; std::getline(f, line); ) {
    if (line.empty() || line[0] == '#') {continue;}
    std::vector<std::string> v;
    std::stringstream s(line);
    for (std::string q; std::getline(s, q, ','); ) {
      v.push_back(q);
    }
    if (v[0] == "craft") {
      Craft c;
      c.name = v[1];
      c.model = v[2];
      c.length = std::stod(v[3]);
      c.beam = std::stod(v[4]);
      c.turnRate = std::stod(v[5]);
      c.x = std::stod(v[6]);
      c.y = std::stod(v[7]);
      c.yaw = std::stod(v[8]);
      c.start = std::stod(v[10]);
      c.speed = c.start > 0 ? 0 : std::stod(v[9]);
      out.push_back(c);
    } else if (v[0] == "route") {
      for (auto & c : out) {
        if (c.name == v[1]) {
          c.route.push_back({std::stod(v[2]), std::stod(v[3]), std::stod(v[4])});
        }
      }
    }
  }
  return out;
}

}  // namespace jaladhi
