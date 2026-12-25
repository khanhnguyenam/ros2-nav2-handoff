#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <functional>

namespace steering::mpc
{
constexpr double wheelbase = .70, radius = 1.51, accel = .50;
struct Point {double x, y, s{}, speed{};};
struct State {double x{}, y{}, yaw{}, v{}, delta{};};
constexpr int steps = 21;
using Rollout = std::array<State, steps>;
using Controls = std::array<double, 4>;

// Maximal feasible speed envelope on a direction-consistent polyline.
// The backward pass reserves braking distance, the forward pass limits acceleration.
inline double profile(std::vector<Point> & p, double cap, double initial, bool terminal)
{
  p.front().s = 0.;
  for (size_t i = 1; i < p.size(); ++i) {
    p[i].s = p[i-1].s + std::hypot(p[i].x-p[i-1].x, p[i].y-p[i-1].y);
  }
  for (size_t i = 0; i < p.size(); ++i) {
    auto & b = p[i];
    b.speed = cap;
    if (!i || i+1 == p.size()) {continue;}
    const auto & a = p[i-1];
    const auto & c = p[i+1];
    const double cross = (b.x-a.x)*(c.y-b.y)-(c.x-b.x)*(b.y-a.y);
    const double den = (b.s-a.s)*(c.s-b.s)*std::hypot(c.x-a.x,c.y-a.y);
    const double k = 2.*std::abs(cross)/std::max(den, 1.e-10);
    b.speed = std::min(cap, std::sqrt(.075/std::max(k, .001)));
  }
  if (terminal) {p.back().speed = 0.;}
  for (size_t i = p.size()-1; i > 0; --i) {
    const auto & b = p[i];
    auto & a = p[i-1];
    a.speed = std::min(a.speed, std::sqrt(b.speed*b.speed + 2.*.26*(b.s-a.s)));
  }
  const double envelope = p.front().speed;
  p.front().speed = std::min(envelope, initial);
  for (size_t i = 1; i < p.size(); ++i) {
    const auto & a = p[i-1];
    auto & b = p[i];
    b.speed = std::min(b.speed, std::sqrt(a.speed*a.speed+2.*accel*(b.s-a.s)));
  }
  return envelope;
}

inline double dt(int i) {return i == 0 ? .05 : .1;}

// Direct shooting with four piecewise-constant acceleration and steering targets.
// Speed is unsigned internally. The gear is fixed throughout one horizon.
inline Rollout solve(const std::vector<Point> & p, int gear, double cap, State start,
                     double steer_rate,
                     const std::function<bool(const Rollout &)> & feasible = {})
{
  Rollout reference{}, candidate{}, best{};
  size_t j = 1;
  double s = 0., v = start.v;
  for (int i = 0; i < steps; ++i) {
    const double h = dt(i);
    s = std::min(p.back().s, s + v*h + .5*accel*h*h);
    while (j+1 < p.size() && p[j].s < s) {++j;}
    const auto & a = p[j-1];
    const auto & b = p[j];
    const double t = (s-a.s)/(b.s-a.s);
    const double dx = b.x-a.x, dy = b.y-a.y;
    v = std::min({cap, v+accel*h, std::sqrt(a.speed*a.speed+2*accel*(s-a.s)),
                  std::sqrt(b.speed*b.speed+2*.38*(b.s-s))});
    reference[i] = {a.x+t*dx, a.y+t*dy, std::atan2(gear*dy,gear*dx), v, 0.};
  }
  const double limit = std::atan(wheelbase/radius);
  double cost = 1.e100;
  Controls steer{}, acceleration{};
  // Seed each block with the signed tangent change on the reference.
  // A reverse gear converts the same yaw change into opposite steering.
  for (int k = 0; k < 4; ++k) {
    const int first = 5*k, last = first+4;
    const auto & a = reference[first];
    const auto & b = reference[last];
    const double chord = std::hypot(b.x-a.x,b.y-a.y);
    if (chord > .01) {
      const double angle = std::remainder(b.yaw-a.yaw, 2.*M_PI);
      steer[k] = std::clamp(std::atan(gear*wheelbase*angle/chord), -limit, limit);
    } else if (k) {
      steer[k] = steer[k-1];
    }
  }
  auto evaluate = [&]() {
    State z = start;
    double loss = 0.;
    for (int i = 0; i < steps; ++i) {
      const int k = std::min(i/5,3);
      const double h = dt(i);
      const double change = std::clamp(steer[k]-z.delta,-steer_rate*h,steer_rate*h);
      z.delta += change;
      z.v = std::clamp(z.v+acceleration[k]*h, 0., cap);
      const double ds = gear*z.v*h;
      const double angle = ds*std::tan(z.delta)/wheelbase;
      z.x += ds*std::cos(z.yaw+.5*angle);
      z.y += ds*std::sin(z.yaw+.5*angle);
      z.yaw += angle;
      candidate[i] = z;
      const auto & r = reference[i];
      const double dx = z.x-r.x, dy = z.y-r.y, dv = z.v-r.v;
      const double heading = std::remainder(z.yaw-r.yaw, 2.*M_PI);
      loss += (i+1 == steps ? 4. : 1.) *
        (26.*(dx*dx+dy*dy) + 2.*heading*heading + 2.*dv*dv) + .3*change*change;
    }
    if (loss >= cost || (feasible && !feasible(candidate))) {return false;}
    cost = loss;
    best = candidate;
    return true;
  };
  if (!evaluate() && feasible) {
    // Seed a slower solution if the nominal tracking trajectory is blocked.
    acceleration.fill(-accel);
    evaluate();
  }
  for (double scale : {1., .5, .25, .125, .0625}) {
    for (int k = 0; k < 4; ++k) {
      auto search = [&](double & u, double bound) {
        const double old = u;
        double chosen = old;
        for (double sign : {-1., 1.}) {
          u = std::clamp(old+sign*scale*bound, -bound, bound);
          if (evaluate()) {chosen = u;}
        }
        u = chosen;
      };
      search(acceleration[k], accel);
      search(steer[k], limit);
    }
  }
  return best;
}
}  // namespace steering::mpc
