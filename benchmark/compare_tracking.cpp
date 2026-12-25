// Deterministic forward-only replay. No ROS publishers or hardware commands.
#include "../src/legged_robot_urdf/src/steering_pid.hpp"
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace steering;
using namespace steering::mpc;
using Path = std::vector<Point>;
constexpr double period = .05, cap = .60, rate = .8;

struct Projection {size_t i; double distance, progress;};
Projection project(const Path & p, const State & z)
{
  Projection best{0,1.e9,0};
  for (size_t i = 1; i < p.size(); ++i) {
    const auto & a = p[i-1];
    const double dx = p[i].x-a.x, dy = p[i].y-a.y, ds = p[i].s-a.s;
    const double k = std::clamp(((z.x-a.x)*dx+(z.y-a.y)*dy)/(ds*ds),0.,1.);
    const double error = std::hypot(z.x-a.x-k*dx,z.y-a.y-k*dy);
    if (error < best.distance) {best = {i-1,error,a.s+k*ds};}
  }
  return best;
}

void trial(const Path & ref, const std::string & mode, int offset, std::ostream & trace, double kp)
{
  State z;
  const double yaw = tangent(ref,0.,1);
  z.x = ref.front().x - offset*.08*std::sin(yaw);
  z.y = ref.front().y + offset*.08*std::cos(yaw);
  z.yaw = yaw + offset*3.*M_PI/180.;
  if (offset == 2) {
    // Approach from rest, 60 cm behind and 30 cm right of the first tangent.
    z.x = ref.front().x - .60*std::cos(yaw) + .30*std::sin(yaw);
    z.y = ref.front().y - .60*std::sin(yaw) - .30*std::cos(yaw);
    z.yaw = yaw;
  }
  SteeringPID pid;
  pid.kp = kp;
  const bool feedback = mode=="PID" || mode=="MPC";
  double nominal = 0., total = 0., peak = 0.;
  for (int step=0; step<=1200; ++step) {
    const auto near = project(ref,z);
    const double goal = std::hypot(z.x-ref.back().x,z.y-ref.back().y);
    total += near.distance*near.distance;
    peak = std::max(peak,near.distance);
    trace << mode << ',' << offset << ',' << step*period << ',' << z.x << ',' << z.y << ','
          << near.distance << ',' << near.progress << ',' << z.v << ',' << z.delta << '\n';
    const bool done = goal<=.25 || (!feedback && nominal>=ref.back().s-.001);
    if (done || step==1200) {
      std::cout << mode << ',' << offset << ',' << (goal<=.25) << ',' << step*period << ','
                << std::sqrt(total/(step+1)) << ',' << peak << ',' << goal << '\n';
      return;
    }
    double v, delta;
    if (!feedback) {
      // Integrate the nominal speed schedule only. No measured pose enters the command.
      const auto b = std::lower_bound(ref.begin()+1,ref.end(),nominal,
        [](const Point & p, double s){return p.s<s;});
      const auto & a = *(b-1);
      const double target = std::min({cap,std::sqrt(a.speed*a.speed+2*accel*(nominal-a.s)),
        std::sqrt(b->speed*b->speed+2*.26*(b->s-nominal))});
      v = std::clamp(target,z.v-accel*period,z.v+accel*period);
      delta = mode=="Straight" ? 0. : feedforward(ref,nominal,1);
      nominal += period*v;
    } else {
      Path local;
      const double c=std::cos(z.yaw), s=std::sin(z.yaw);
      for (size_t j=near.i; j<ref.size(); ++j) {
        const double x=ref[j].x-z.x, y=ref[j].y-z.y;
        local.push_back({c*x+s*y,-s*x+c*y});
        if (ref[j].s-near.progress>3.) {break;}
      }
      const double envelope = profile(local,cap,z.v,near.i+local.size()==ref.size());
      const double bound = std::min(cap,std::max(envelope,z.v-accel*period));
      if (mode=="MPC") {
        const auto u=solve(local,1,bound,{0.,0.,0.,z.v,z.delta},rate).front();
        v=u.v;
        delta=u.delta;
      } else {
        v=std::min(bound,z.v+accel*period);
        delta=pid.step(local,1,z.delta,rate,period);
      }
    }
    const double limit=std::atan(wheelbase/radius);
    z.delta = std::clamp(std::clamp(delta,-limit,limit),z.delta-rate*period,z.delta+rate*period);
    z.v = std::clamp(v,0.,cap);
    const double ds=z.v*period, dh=ds*std::tan(z.delta)/wheelbase;
    z.x += ds*std::cos(z.yaw+.5*dh);
    z.y += ds*std::sin(z.yaw+.5*dh);
    z.yaw += dh;
  }
}

int main(int argc, char ** argv)
{
  double kp = SteeringPID{}.kp;
  if (argc == 3 && std::string(argv[1]) == "--pid-kp") {
    size_t used = 0;
    kp = std::stod(argv[2], &used);
    if (!std::isfinite(kp) || kp < 0 || argv[2][used]) {
      throw std::invalid_argument("Expected a finite nonnegative PID gain");
    }
  } else if (argc != 1) {
    std::cerr << "Usage: compare_tracking [--pid-kp VALUE]\n";
    return 2;
  }
  std::ifstream input("reference.csv");
  Path ref;
  double x,y;
  char comma;
  while (input >> x >> comma >> y) {
    if (comma!=',' || (!ref.empty() && std::hypot(x-ref.back().x,y-ref.back().y)<1e-6)) {
      throw std::runtime_error("Invalid path");
    }
    ref.push_back({x,y});
  }
  if (ref.size()<3) {throw std::runtime_error("Missing reference.csv");}
  profile(ref,cap,cap,true);
  std::ofstream trace("samples.csv");
  trace.precision(12);
  trace << "mode,offset,time_s,x_m,y_m,error_m,progress_m,speed_mps,steering_rad\n";
  std::cout << "mode,offset,goal_reached,duration_s,rms_m,peak_m,goal_error_m\n";
  for (auto mode : {"MPC","PID"}) {trial(ref,mode,2,trace,kp);}
  for (int offset : {0,-1,1}) {
    for (auto mode : {"MPC","PID","Feedforward","Straight"}) {trial(ref,mode,offset,trace,kp);}
  }
}
