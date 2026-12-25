// Preserve Nav2's collision checking while preventing nearest-point pruning
// from jumping across overlapping forward and reverse sections.
#include <algorithm>
#include <cmath>
#include <deque>
#include <tf2/utils.h>
#include "steering_pid.hpp"
#include <visualization_msgs/msg/marker_array.hpp>
#include <nav2_core/exceptions.hpp>
#include <nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace steering
{
using Base = nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController;
using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::PoseStamped;
using Command = geometry_msgs::msg::TwistStamped;

class SegmentedController : public Base
{
  std::deque<Path> segments_;
  int64_t stationary_since_{-1};
  bool intermediate_{false};

  std::string tracking_;
  SteeringPID pid_;
  int64_t pid_stamp_{-1};
  void resetPID()
  {
    pid_.reset();
    pid_stamp_ = -1;
    if (tracking_ == "pid") {last_delta_ = 0.; last_v_ = 0.;}
  }
  double steer_rate_{}, last_delta_{}, last_v_{};
  Command predict(const Pose & pose, const geometry_msgs::msg::Twist & velocity)
  {
    std::lock_guard<std::mutex> guard(mutex_);
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
    const auto local = transformGlobalPlan(pose);
    const auto & section = segments_.front().poses;
    Command cmd;
    cmd.header = pose.header;
    if (section.size() < 2 || local.poses.empty()) {return cmd;}
    const auto & origin = section.front().pose;
    const double yaw0 = tf2::getYaw(origin.orientation);
    int gear = 1;
    for (const auto & waypoint : section) {
      const auto & q = waypoint.pose.position;
      const double along = (q.x-origin.position.x)*std::cos(yaw0) +
        (q.y-origin.position.y)*std::sin(yaw0);
      if (std::abs(along) > 1.e-5) {gear = along < 0. ? -1 : 1; break;}
    }
    if (gear*velocity.linear.x < -.03) {return cmd;}
    std::vector<mpc::Point> points;
    points.reserve(local.poses.size()+1);
    for (const auto & waypoint : local.poses) {
      const auto & q = waypoint.pose.position;
      if (points.empty() || std::hypot(q.x-points.back().x,q.y-points.back().y) > .001) {
        points.push_back({q.x,q.y});
      }
    }
    if (points.size() == 1) {
      if (std::hypot(points[0].x, points[0].y) < .01) {return cmd;}
      points.insert(points.begin(), {0.,0.});
    }
    const double cap = std::min(gear < 0 ? .20 : .60, desired_linear_vel_);
    if (cap <= 0.) {return cmd;}
    const double measured = std::clamp(gear*velocity.linear.x, 0., cap);
    const double speed = std::clamp(gear*last_v_, measured,
      std::min(cap, measured + .06));
    const double envelope = mpc::profile(
      points, cap, speed, local.poses.size() == global_plan_.poses.size());
    // The speed envelope is a constraint, not merely a tracking penalty.
    // Do not let delayed odometry hold the command high on entry to a bend.
    const double bound = std::min(cap, std::max(envelope, std::abs(last_v_)-.025));
    const mpc::State initial{0.,0.,0.,speed,last_delta_};
    const double yaw = tf2::getYaw(pose.pose.orientation);
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto safe = [&](const mpc::Rollout & path) {
      for (const auto & z : path) {
        const double x = pose.pose.position.x+c*z.x-s*z.y;
        const double y = pose.pose.position.y+s*z.x+c*z.y;
        if (inCollision(x,y,yaw+z.yaw)) {return false;}
      }
      const double v = gear*path.front().v;
      const double w = v*std::tan(path.front().delta)/mpc::wheelbase;
      return !isCollisionImminent(pose,v,w,points.back().s);
    };
    if (tracking_ == "pid") {
      const auto now = clock_->now().nanoseconds();
      double dt = (now-pid_stamp_)*1e-9;
      if (pid_stamp_ < 0 || dt <= 0. || dt > .25) {
        pid_.reset();
        dt = .05;
      }
      pid_stamp_ = now;
      const double delta = pid_.step(points,gear,last_delta_,steer_rate_,dt);
      const double v = gear*std::min(bound, speed+mpc::accel*dt);
      const double w = v*std::tan(delta)/mpc::wheelbase;
      // Keep a minimum checked arc at startup. Resetting speed after a
      // blocked command must not make the same obstacle disappear.
      const double check_v = gear*std::max({.15, measured, std::abs(v)});
      const double check_w = check_v*std::tan(delta)/mpc::wheelbase;
      if (isCollisionImminent(pose,check_v,check_w,points.back().s)) {
        resetPID();
        throw nav2_core::PlannerException("PID predicted collision ahead");
      }
      last_v_ = cmd.twist.linear.x = v;
      last_delta_ = delta;
      cmd.twist.angular.z = w;
      return cmd;
    }
    auto path = mpc::solve(points, gear, bound, initial, steer_rate_);
    if (!safe(path)) {
      // Re-optimize locally before aborting FollowPath. Every alternative
      // must pass both the swept footprint and constant-command checks.
      path = mpc::solve(points, gear, bound, initial, steer_rate_, safe);
      if (path.front().v < .001 || !safe(path)) {
        last_v_ = 0.;
        throw nav2_core::PlannerException("MPC predicted collision ahead");
      }
    }
    const auto & u = path.front();
    const double v = gear*u.v, w = v*std::tan(u.delta)/mpc::wheelbase;
    last_v_ = v;
    last_delta_ = u.delta;
    cmd.twist.linear.x = v;
    cmd.twist.angular.z = w;
    return cmd;
  }

  // Only use arc tracking for a short, constant-curvature reverse section.
  // A carrot near its endpoint can otherwise reverse steering too early.
  static double reverseArc(const Path & path)
  {
    const auto & p = path.poses;
    if (p.size() < 4) {return 0.;}
    double sum = 0., length = 0., first = 0.;
    for (size_t i = 1; i < p.size(); ++i) {
      const auto & a = p[i-1].pose;
      const auto & b = p[i].pose;
      const double yaw = 2.*std::atan2(a.orientation.z, a.orientation.w);
      const double dx = b.position.x-a.position.x, dy = b.position.y-a.position.y;
      const double ds = std::hypot(dx, dy);
      if (ds < 1.e-6 || dx*std::cos(yaw)+dy*std::sin(yaw) >= 0.) {return 0.;}
      const double change = std::remainder(
        2.*std::atan2(b.orientation.z, b.orientation.w)-yaw, 2.*M_PI);
      if (i == 1) {first = change/ds;}
      if (std::abs(change/ds-first) > .01) {return 0.;}
      sum += change;
      length += ds;
    }
    return length <= 1.5 && std::abs(sum) > .05 ? sum/length : 0.;
  }

  using Markers = visualization_msgs::msg::MarkerArray;
  using Marker = visualization_msgs::msg::Marker;
  rclcpp_lifecycle::LifecyclePublisher<Markers>::SharedPtr preview_;
  int64_t last_preview_{-1};

  // Show the remaining path after pruning by Pure Pursuit plus every pending section.
  // Never search for the closest point across a reversal.
  void preview()
  {
    if (!preview_ || !preview_->is_activated() || !preview_->get_subscription_count()) return;
    const auto now = clock_->now();
    if (last_preview_ >= 0 && now.nanoseconds() >= last_preview_ &&
        now.nanoseconds()-last_preview_ < 100000000) return;
    last_preview_ = now.nanoseconds();
    Markers output;
    Marker m;
    m.header.frame_id = global_plan_.header.frame_id;
    m.header.stamp = now;
    m.action = Marker::DELETEALL;
    output.markers.push_back(m);
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.;
    m.color.a = 1.f;
    m.lifetime = rclcpp::Duration::from_seconds(.55);
    for (size_t i=0; i<segments_.size(); ++i) {
      const auto & pts = (i == 0 ? global_plan_ : segments_[i]).poses;
      if (pts.size()<2) continue;
      const auto & a = pts.front().pose;
      const double yaw = 2.*std::atan2(a.orientation.z,a.orientation.w);
      bool reverse = false;
      for (size_t j=1; j<pts.size(); ++j) {
        const auto & b = pts[j].pose.position;
        const double along = (b.x-a.position.x)*std::cos(yaw)+(b.y-a.position.y)*std::sin(yaw);
        if (std::abs(along)>1e-5) {reverse = along<0; break;}
      }
      m.ns = reverse ? "Reverse" : "Forward";
      m.id = static_cast<int>(i);
      m.type = Marker::LINE_STRIP;
      m.color.r = reverse ? 1.f : .03f;
      m.color.g = reverse ? .33f : .67f;
      m.color.b = reverse ? .02f : .25f;
      m.scale.x = reverse ? .085 : .055;
      m.scale.y = m.scale.z = 0.;
      m.points.clear();
      m.points.reserve(pts.size());
      for (const auto & pose : pts) {
        auto point = pose.pose.position;
        point.z = reverse ? .095 : .06;
        m.points.push_back(point);
      }
      output.markers.push_back(m);
      if (reverse) {
        // Arrow follows motion rather than the vehicle heading.
        const auto mid = m.points.size()/2;
        const auto span = std::max<size_t>(1,m.points.size()/5);
        const auto start = m.points[mid-span];
        const auto end = m.points[std::min(mid+span,m.points.size()-1)];
        m.ns = "Reverse direction";
        m.type = Marker::ARROW;
        m.scale.x = .09;
        m.scale.y = .20;
        m.scale.z = .14;
        m.points = {start,end};
        output.markers.push_back(m);
      }
      if (i+1 < segments_.size()) {
        m.ns = "Stop and change direction";
        m.type = Marker::SPHERE_LIST;
        m.scale.x = m.scale.y = m.scale.z = .14;
        m.color.r = .52f; m.color.g = .10f; m.color.b = .95f;
        m.points = {pts.back().pose.position};
        m.points.front().z = .12;
        output.markers.push_back(m);
      }
    }
    preview_->publish(output);
  }

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
                 std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
                 std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    Base::configure(parent,name,tf,costmap);
    auto node = parent.lock();
    const auto key = name + ".tracking";
    const auto rate = name + ".steering_rate";
    if (!node->has_parameter(key)) {node->declare_parameter(key, std::string("rpp"));}
    if (!node->has_parameter(rate)) {node->declare_parameter(rate, .8);}
    tracking_ = node->get_parameter(key).as_string();
    if (tracking_ != "mpc" && tracking_ != "pid" && tracking_ != "rpp") {
      throw std::invalid_argument("Unknown tracking controller");
    }
    auto gain = [&](const std::string & suffix, double & value) {
      const auto parameter = name + ".pid." + suffix;
      if (!node->has_parameter(parameter)) {node->declare_parameter(parameter,value);}
      value = node->get_parameter(parameter).as_double();
      if (!std::isfinite(value) || value < 0.) {throw std::invalid_argument(parameter);}
    };
    gain("kp",pid_.kp);
    gain("ki",pid_.ki);
    gain("kd",pid_.kd);
    steer_rate_ = node->get_parameter(rate).as_double();
    if (!(steer_rate_ > 0 && std::isfinite(steer_rate_))) {
      throw std::invalid_argument("Invalid steering rate");
    }
    RCLCPP_INFO(logger_, "Segment tracking: %s", tracking_.c_str());
    preview_ = parent.lock()->create_publisher<Markers>("maneuver_plan", 1);
  }

  void activate() override {Base::activate(); preview_->on_activate();}
  void deactivate() override {preview_->on_deactivate(); Base::deactivate();}
  void cleanup() override {preview_.reset(); Base::cleanup();}

  void setPlan(const Path & path) override
  {
    resetPID();
    last_preview_ = -1;
    last_v_ = 0.;
    // Replanning at 5 Hz must not restart the 900 ms stop at the same cusp.
    const bool stopping = stationary_since_ >= 0 && segments_.size() > 1 &&
      segments_.front().header.frame_id == path.header.frame_id;
    geometry_msgs::msg::Point previous_stop;
    if (stopping) {previous_stop = segments_.front().poses.back().pose.position;}
    segments_.clear();
    intermediate_ = false;
    const auto & pts = path.poses;
    size_t begin = 0;
    for (size_t i = 1; i <= pts.size(); ++i) {
      if (i < pts.size()) {
        if (i + 1 == pts.size()) {continue;}
        const auto & a = pts[i-1].pose.position;
        const auto & b = pts[i].pose.position;
        const auto & c = pts[i+1].pose.position;
        if ((b.x-a.x)*(c.x-b.x) + (b.y-a.y)*(c.y-b.y) >= 0.) {continue;}
      }
      segments_.emplace_back();
      auto & section = segments_.back();
      section.header = path.header;
      section.poses.assign(pts.begin()+begin, pts.begin()+std::min(i+1, pts.size()));
      begin = i;
    }
    if (stopping && segments_.size() > 1) {
      const auto & next = segments_.front().poses.back().pose.position;
      if (std::hypot(previous_stop.x - next.x, previous_stop.y - next.y) > 0.05) {
        stationary_since_ = -1;
      }
    } else {
      stationary_since_ = -1;
    }
    Base::setPlan(segments_.empty() ? path : segments_.front());
  }

  Command computeVelocityCommands(
    const Pose & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    preview();
    if (segments_.size() > 1) {
      const auto & section = segments_.front();
      Pose current;
      if (!transformPose(section.header.frame_id, pose, current)) {
        throw nav2_core::PlannerException("Missing base pose for direction change");
      }
      const auto & end = section.poses.back().pose.position;
      const auto & before = section.poses[section.poses.size()-2].pose.position;
      const double dx = end.x-current.pose.position.x, dy = end.y-current.pose.position.y;
      const double tx = end.x-before.x, ty = end.y-before.y;
      if (std::hypot(dx, dy) < 0.25 && dx*tx+dy*ty <= 0.045*std::hypot(tx, ty)) {
        const auto now = clock_->now().nanoseconds();
        if (std::abs(velocity.linear.x) > .015 || std::abs(velocity.angular.z) > .03) {
          stationary_since_ = -1;
        } else if (stationary_since_ < 0 || now < stationary_since_) {
          stationary_since_ = now;
        } else if (now - stationary_since_ >= 900000000) {
          resetPID();
          segments_.pop_front();
          last_delta_ = 0.;  // The drive receives zero Twist throughout the stop.
          intermediate_ = true;
          Base::setPlan(segments_.front());
          stationary_since_ = -1;
          RCLCPP_INFO(logger_, "Stopped at cusp, %zu segments remaining", segments_.size());
        }
        last_v_ = 0.;
        Command stop;
        stop.header = pose.header;
        return stop;
      }
      stationary_since_ = -1;
      const double curve = tracking_ == "rpp" && intermediate_ ? reverseArc(section) : 0.;
      if (curve != 0.) {
        auto cmd = Base::computeVelocityCommands(pose, velocity, checker);
        const double speed = std::min(.20, std::abs(cmd.twist.linear.x));
        const auto & q = current.pose.orientation;
        const auto & target = section.poses.back().pose.orientation;
        const double error = std::remainder(2.*(std::atan2(target.z,target.w) -
          std::atan2(q.z,q.w)), 2.*M_PI) - curve*std::hypot(dx,dy);
        // Negative velocity reverses steering for the same yaw direction.
        // Keep heading feedback from unwinding a planned counter-steer.
        const double limit = 1./1.51;
        const double magnitude = std::clamp(
          std::copysign(1., curve) * (curve + 2.*error),
          std::min(.85 * std::abs(curve), limit), limit);
        const double omega = speed * std::copysign(magnitude, curve);
        std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> lock(*costmap_->getMutex());
        if (isCollisionImminent(pose, -speed, omega, std::hypot(dx,dy))) {
          throw nav2_core::PlannerException("Collision on reverse arc");
        }
        cmd.twist.linear.x = -speed;
        cmd.twist.angular.z = omega;
        return cmd;
      }
    }
    if (tracking_ != "rpp" && !segments_.empty()) {return predict(pose, velocity);}
    return Base::computeVelocityCommands(pose, velocity, checker);
  }
};
}  // namespace steering

PLUGINLIB_EXPORT_CLASS(steering::SegmentedController, nav2_core::Controller)
