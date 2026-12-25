// Standalone check of the speed envelope and the receding-horizon bicycle model.
#include "../src/legged_robot_urdf/src/steering_mpc.hpp"
#include <cassert>
#include <chrono>
#include <iostream>

using namespace steering::mpc;
int main()
{
  const auto begin = std::chrono::steady_clock::now();
  int solves = 0;
  for (const int gear : {-1, 1}) {
    for (const double k : {-1./radius, 0., 1./radius}) {
      const double cap = gear == 1 ? .6 : .2;
      State car;
      for (int iteration = 0; iteration < 300; ++iteration) {
        std::vector<Point> p;
        for (int i = 0; i <= 100; ++i) {
          const double d = gear*i*.02, angle = k*d;
          const double x = k ? std::sin(angle)/k : d;
          const double y = k ? (1.-std::cos(angle))/k : 0.;
          const double c = std::cos(car.yaw), s = std::sin(car.yaw);
          p.push_back({c*(x-car.x)+s*(y-car.y), -s*(x-car.x)+c*(y-car.y)});
        }
        const auto distance = [](Point a){return std::hypot(a.x,a.y);};
        if (distance(p.back()) < .05) {break;}
        const auto nearest = std::min_element(p.begin(),p.end(),
          [&](Point a, Point b){return distance(a)<distance(b);});
        assert(distance(*nearest) < .12);
        p.erase(p.begin(),nearest);
        assert(p.size() >= 2);
        profile(p,cap,car.v,true);
        assert(p.back().speed == 0.);
        const auto path = solve(p,gear,cap,{0.,0.,0.,car.v,car.delta},.8);
        ++solves;
        const auto u = path.front();
        assert(std::abs(u.delta-car.delta) <= .04001);
        assert(std::abs(u.v-car.v) <= .02501 && u.v <= cap && u.v >= 0.);
        assert(std::abs(std::tan(u.delta)/wheelbase) <= 1./radius+1.e-9);
        car.x += gear*u.v*dt(0)*std::cos(car.yaw);
        car.y += gear*u.v*dt(0)*std::sin(car.yaw);
        car.yaw += u.yaw;
        car.v = u.v;
        car.delta = u.delta;
        assert(iteration < 299);
      }
    }
  }
  // A braking solution must be found if the nominal horizon hits a wall.
  std::vector<Point> straight{{0., 0.}, {1., 0.}, {2., 0.}};
  profile(straight, .60, .35, true);
  const State moving{0.,0.,0.,.35,0.};
  const auto clear = [](const Rollout & path) {
    for (const auto & z : path) {if (z.x >= .20) {return false;}}
    return true;
  };
  assert(!clear(solve(straight, 1, .60, moving, .8)));
  const auto braking = solve(straight, 1, .60, moving, .8, clear);
  assert(clear(braking) && braking.front().v > .3 && braking.front().v < moving.v);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();
  std::cout << solves << " updates, " << 1.e6*seconds/solves << " us/update including test geometry\n";
}
