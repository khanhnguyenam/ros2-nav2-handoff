#pragma once
#include "steering_mpc.hpp"

namespace steering
{
// Signed distances along the current gear segment must be strictly increasing.
inline double tangent(const std::vector<mpc::Point> & p, double s, int gear)
{
  auto it = std::lower_bound(p.begin()+1, p.end(), s,
    [](const auto & point, double distance) {return point.s < distance;});
  if (it == p.end()) {--it;}
  const auto & a = *(it-1);
  return std::atan2(gear*(it->y-a.y), gear*(it->x-a.x));
}

inline double feedforward(const std::vector<mpc::Point> & p, double s, int gear)
{
  // Preview curvature over the next 24 cm. Use a backward window at the end.
  const double end = std::min(s+.24, p.back().s);
  const double begin = std::max(0.,end-.24);
  const double span = end-begin;
  if (span < .001) {return 0.;}
  const double change = std::remainder(
    tangent(p, end-.1*span, gear)-tangent(p, begin+.1*span, gear),2*M_PI);
  return std::atan(mpc::wheelbase*gear*change/(.8*span));
}

struct SteeringPID
{
  double kp{1.25}, ki{.035}, kd{.12};
  double integral{}, derivative{}, previous{};
  bool initialized{false};

  void reset()
  {
    integral = derivative = previous = 0.;
    initialized = false;
  }

  double step(const std::vector<mpc::Point> & p, int gear, double last,
              double rate, double dt)
  {
    const double heading = tangent(p, .06, gear);
    const double cross = p.front().y*std::cos(heading)-p.front().x*std::sin(heading);
    const double error = cross + gear*1.35*heading;
    const double slope = initialized ? (error-previous)/dt : 0.;
    derivative += dt/(.15+dt)*(slope-derivative);
    initialized = true;
    previous = error;
    const double limit = std::atan(mpc::wheelbase/mpc::radius);
    const double proposed = std::clamp(integral + error*dt, -.5, .5);
    const double raw = feedforward(p,0.,gear) + kp*error + ki*proposed + kd*derivative;
    const double delta = std::clamp(std::clamp(raw,-limit,limit),last-rate*dt,last+rate*dt);
    if ((raw-delta)*error <= 0.) {integral = proposed;}
    return delta;
  }
};
}  // namespace steering
