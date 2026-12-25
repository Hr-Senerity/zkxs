#include "aether_dwb_hot/track_body.hpp"
#include "aether_dwb_hot/navigation_output.hpp"
#include "aether_cost_aware_smac/retreat_window.hpp"
#include "retreat_limits.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cmath>
#include <cstring>
#include <deque>
#include <mutex>
#include <numbers>
#include <optional>
#include <rclcpp/logging.hpp>
#include <vector>
#include <nav2_core/controller.hpp>
#include <nav2_core/controller_exceptions.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/utils.h>
#include <aether_dwb_hot/hot_checkers.hpp>

namespace aether_mppi_planner
{
namespace body = aether_dwb_hot::body;
namespace envelope = aether_cost_aware_smac::retreat;
namespace
{
using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Path = nav_msgs::msg::Path;
using Pose = geometry_msgs::msg::Pose;
using Twist = geometry_msgs::msg::Twist;
using Clock = std::chrono::steady_clock;
using Map = nav2_costmap_2d::Costmap2DROS;
constexpr double pi = std::numbers::pi;
struct State
{
  double x, y, yaw;
};
double wrap(double x) { return std::remainder(x, 2. * pi); }
State state(const Pose & p)
{
  const auto & q = p.orientation;
  const double n = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
  if (!std::isfinite(p.position.x) || !std::isfinite(p.position.y) || !std::isfinite(n) ||
      std::abs(n - 1.) > .01)
  {
    throw nav2_core::ControllerException("Invalid retreat pose");
  }
  return {p.position.x, p.position.y, tf2::getYaw(p.orientation)};
}
State transform(const State & base, const State & p)
{
  const double c = std::cos(base.yaw), s = std::sin(base.yaw);
  return {base.x + c * p.x - s * p.y, base.y + s * p.x + c * p.y, wrap(base.yaw + p.yaw)};
}
State local(const State & base, const State & p)
{
  const double x = p.x - base.x, y = p.y - base.y, c = std::cos(base.yaw), s = std::sin(base.yaw);
  return {c * x + s * y, -s * x + c * y, wrap(p.yaw - base.yaw)};
}
double norm(const State & p) { return std::hypot(p.x, p.y); }
State arc(double d, double angle)
{
  const double half = angle * .5;
  const double chord = d * (std::abs(half) < 1.e-7 ? 1. : std::sin(half) / half);
  return {-chord * std::cos(half), -chord * std::sin(half), angle};
}
bool physical(const body::Envelope & shape_, const State & p)
{
  return p.x <= shape_.nose + 1.e-9 && p.x >= -shape_.tail - 1.e-9 &&
         p.y <= shape_.port + 1.e-9 && p.y >= -shape_.starboard - 1.e-9;
}
struct CoverageGap {double x, y;};
struct NeedAllRays {};
constexpr auto coverage_timeout = std::chrono::milliseconds(210);
class Visibility;
struct Observed
{
  Clock::time_point when;
  State pose;
  std::shared_ptr<const Visibility> rays;
};
struct Samples
{
  std::deque<Observed> seen;
  Odom::ConstSharedPtr odom;
  Cloud::ConstSharedPtr scan;
  Clock::time_point wheel_at{}, scan_at{};
  std::deque<std::pair<Clock::time_point, State>> trail;
};
void require(bool yes, const char * reason)
{
  if (!yes)
  {
    throw nav2_core::ControllerException(reason);
  }
}

// Ray traversal over a 2 cm grid in the current body frame. A beam ending in
// the sweep always vetoes motion, including before the costmap updates.
class Visibility
{
  static constexpr int size = 80;
  std::array<unsigned char, size * size> cells_{};
  static int index(double x, double y)
  {
    if (!(std::abs(x) < .79 && std::abs(y) < .79))
    {
      return -1;
    }
    return static_cast<int>((x + .80) * 50) + size * static_cast<int>((y + .80) * 50);
  }

 public:
  std::vector<State> hits;
  bool partial_rays{false};
  Visibility(const body::Envelope & shape_, const Cloud & cloud, const tf2::Transform & lidar, bool quick = false,
             const tf2::Transform * mount = nullptr)
  {
    partial_rays = quick && static_cast<size_t>(cloud.width) * cloud.height > 24000;
    require(cloud.width && cloud.height && !cloud.is_bigendian && cloud.point_step >= 12 &&
                cloud.row_step == static_cast<size_t>(cloud.width) * cloud.point_step &&
                cloud.data.size() == static_cast<size_t>(cloud.row_step) * cloud.height,
            "Invalid LiDAR scan");
    std::array<size_t, 3> offsets{};
    for (size_t axis = 0; axis < 3; ++axis)
    {
      const auto it = std::find_if(cloud.fields.begin(), cloud.fields.end(),
                                   [&](const auto & f)
                                   {
                                     return f.name == std::string(1, "xyz"[axis]) && f.count == 1 &&
                                            f.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
                                            f.offset <= cloud.point_step - 4;
                                   });
      require(it != cloud.fields.end(), "Missing XYZ");
      offsets[axis] = it->offset;
    }
    const auto o = lidar.getOrigin();
    require(o.length() < 1.0, "Bad scan transform");
    const size_t stride = 7 * static_cast<size_t>(cloud.point_step);
    for (size_t i = 0; i < cloud.data.size(); i += cloud.point_step)
    {
      float v[3];
      for (int j = 0; j < 3; ++j)
      {
        std::memcpy(&v[j], cloud.data.data() + i + offsets[j], 4);
      }
      const tf2::Vector3 raw(v[0], v[1], v[2]);
      const double range_squared = raw.length2();
      if (!body::usableReturn(range_squared))
      {
        continue;
      }
      const double len = std::sqrt(range_squared);
      if (mount && len < 1.5) {
        // Test the return at acquisition too. Compensation for a receding
        // vehicle must not move a new contact outside the guard.
        const auto sampled = *mount * raw;
        if (sampled.z() >= .05 && sampled.z() <= .50 &&
            shape_.intrudes(sampled.x(), sampled.y())) {
          hits.push_back({sampled.x(), sampled.y(), 0.});
        }
      }
      const auto end = lidar * raw;
      const State point{end.x(), end.y(), 0.};
      if (end.z() >= .05 && end.z() <= .5 && norm(point) < .9)
      {
        hits.push_back(point);
        const int k = index(point.x, point.y);
        if (k >= 0)
        {
          cells_[k] |= 4;
        }
      }
      // Every obstacle endpoint above is mandatory. For dense Airy clouds
      // first prove upper coverage with fewer rays. Any missing proof
      // triggers a full traversal of this same scan in checkSweep().
      if (len < .2 || (partial_rays && i % stride != 0)) {continue;}
      const auto delta = (end - o) / len;
      for (double d = .02; d < std::min(len - .04, 1.6); d += .014)
      {
        const auto q = o + delta * d;
        if (std::abs(q.x()) > .80 || std::abs(q.y()) > .80)
        {
          break;
        }
        if (q.z() < .05 || q.z() > .50)
        {
          continue;
        }
        const int k = index(q.x(), q.y());
        if (k >= 0)
        {
          cells_[k] |= q.z() < .22 ? 1 : 2;
        }
      }
    }
  }
  // Adjacent cell centres are at most 2.83 cm away.
  int mask(double x, double y) const
  {
    int m = 0;
    for (int i = -1; i <= 1; ++i)
    {
      for (int j = -1; j <= 1; ++j)
      {
        const int k = index(x + .02 * i, y + .02 * j);
        if (k >= 0)
        {
          m |= cells_[k];
        }
      }
    }
    return m;
  }
};
}  // namespace

class ArcRetreat final : public nav2_core::Controller
{
 public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
                 std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<Map> map) override
  {
    const auto node = parent.lock();
    if (!node) {throw std::runtime_error("Retreat controller node unavailable");}
    shape_ = body::configured(*node);
    map_ = map;
    tf_ = tf;
    clock_ = node->get_clock();
    gate_ = aether_dwb_hot::maneuverGate(map);
    checked_ = aether_dwb_hot::arcSample(node);
    native_ = loader_.createSharedInstance("nav2_mppi_controller::MPPIController");
    native_->configure(parent, name, tf, map);
    const auto option = [&](const std::string & key, bool fallback)
    {
      if (!node->has_parameter(key))
      {
        node->declare_parameter(key, fallback);
      }
      return node->get_parameter(key).as_bool();
    };
    require_low_coverage_ = option(name + ".require_low_ray_coverage", true);
    reuse_ = option(name + ".closed_site_recent_track", false) && require_low_coverage_;
    scan_ = node->create_subscription<Cloud>(
        "/lidar/points_raw", rclcpp::SensorDataQoS().keep_last(1),
        [this](Cloud::ConstSharedPtr c)
        {
          const auto now = Clock::now();
          Odom::ConstSharedPtr odom;
          {
            std::lock_guard lock(mutex_);
            samples_.scan = c;
            samples_.scan_at = now;
            scan_arrived_.notify_one();
            odom = samples_.odom;
            if (!reuse_ || !odom || samples_.trail.empty() || c->header.frame_id != "lidar_link" ||
                !fresh(c->header.stamp, .25) || !fresh(odom->header.stamp, .20) ||
                odom->twist.twist.linear.x <= .015 || odom->child_frame_id != "base_link" ||
                (!samples_.seen.empty() &&
                 now - samples_.seen.back().when < std::chrono::milliseconds(150)))
            {
              return;
            }
          }
          // Closed course only. Register side rays in continuous wheel odometry.
          // Retain observations only during uninterrupted forward travel.
          try
          {
            const auto q = state(odom->pose.pose);
            tf2::Transform lidar;
            const auto tf = tf_->lookupTransform(odom->header.frame_id, "lidar_link",
                                                 rclcpp::Time(c->header.stamp))
                                .transform;
            tf2::fromMsg(tf, lidar);
            tf2::Quaternion rotation;
            rotation.setRPY(0., 0., q.yaw);
            const tf2::Transform base(rotation, tf2::Vector3(q.x, q.y, 0.));
            auto rays = std::make_shared<Visibility>(shape_, *c, base.inverseTimes(lidar));
            std::lock_guard lock(mutex_);
            if (!samples_.trail.empty() && samples_.odom == odom)
            {
              samples_.seen.push_back({now, q, rays});
              if (samples_.seen.size() > 12)
              {
                samples_.seen.pop_front();
              }
            }
          }
          catch (const std::exception &)
          {
            // A missing transform cannot supply evidence for an unseen area.
          }
        });
    odom_ = node->create_subscription<Odom>(
        "/odom", rclcpp::SensorDataQoS().keep_last(1),
        [this](Odom::ConstSharedPtr o)
        {
          const auto now = Clock::now();
          std::lock_guard lock(mutex_);
          auto & trail = samples_.trail;
          try
          {
            const auto q = state(o->pose.pose);
            const auto & v = o->twist.twist;
            if (!samples_.odom || samples_.odom->header.frame_id != o->header.frame_id ||
                samples_.odom->child_frame_id != o->child_frame_id ||
                now - samples_.wheel_at > std::chrono::milliseconds(180) ||
                rclcpp::Time(o->header.stamp) <= rclcpp::Time(samples_.odom->header.stamp) ||
                !fresh(o->header.stamp, .2) || !std::isfinite(v.linear.x) || v.linear.x < -.015 ||
                v.linear.x > .48 || !std::isfinite(v.angular.z) || std::abs(v.angular.z) > 1.4)
            {
              trail.clear();
            }
            if (!trail.empty())
            {
              auto delta = local(trail.back().second, q);
              if (norm(delta) > .07 || std::abs(delta.yaw) > .16 || delta.x < -.012)
              {
                trail.clear();
              }
            }
            while (!trail.empty() && now - trail.front().first > std::chrono::seconds(12))
            {
              trail.pop_front();
            }
            if (trail.empty())
            {
              samples_.seen.clear();
            }
            if (reuse_ && fresh(o->header.stamp, .20) && v.linear.x > .015 && v.linear.x <= .48 &&
                (trail.empty() || norm(local(trail.back().second, q)) >= .008))
            {
              trail.emplace_back(now, q);
            }
          }
          catch (const std::exception &)
          {
            trail.clear();
          }
          samples_.odom = o;
          samples_.wheel_at = now;
        });
  }

  void activate() override { native_->activate(); }
  void deactivate() override
  {
    native_->deactivate();
    clearHistory();
  }
  void cleanup() override
  {
    scan_.reset();
    odom_.reset();
    clearHistory();
    native_->cleanup();
    native_.reset();
    map_.reset();
    tf_.reset();
  }
  void reset() override
  {
    native_->reset();
    path_.poses.clear();
    gate_->store(false);
    trail_.clear();
    seen_.clear();
    start_.reset();
    still_.reset();
    scan_wait_.reset();
    waiting_stamp_ = missing_stamp_ = 0;
    coverage_credit_ = Clock::duration::zero();
    coverage_wait_.reset();
    issued_ = moving_ = braking_ = false;
  }
  void setSpeedLimit(const double & speed, const bool & percentage) override
  {
    native_->setSpeedLimit(speed, percentage);
  }
  void setPlan(const Path & plan) override
  {
    require(path_.poses.empty() && plan.header.frame_id == map_->getGlobalFrameID() &&
                plan.poses.size() >= 2 && plan.poses.size() <= 1 + std::ceil(
                  envelope::maxLength / envelope::stepLength) + 1,
            "ArcRetreat requires a new bounded reverse path");
    const auto from = state(plan.poses.front().pose);
    const auto end = local(from, state(plan.poses.back().pose));
    const double angle = end.yaw, half = angle * .5;
    const double length = norm(end) * (std::abs(half) < 1.e-7 ? 1. : half / std::sin(half));
    const auto steps = plan.poses.size() - 1;
    require(length >= envelope::minLength - 1.e-7 && length <= envelope::maxLength + 1.e-7 &&
                length / steps <= envelope::stepLength + 1.e-7 &&
                std::abs(angle) <= envelope::maxTurn + 1.e-7 &&
                std::abs(angle) <= envelope::maxCurvature * length + 1.e-7,
            "Invalid reverse distance or turn");
    for (size_t i = 0; i <= steps; ++i)
    {
      const auto delta = local(arc(length * i / steps, angle * i / steps),
                               local(from, state(plan.poses[i].pose)));
      require(plan.poses[i].header.frame_id == plan.header.frame_id &&
                  norm(delta) < .001 && std::abs(delta.yaw) < .001, "Invalid reverse prefix");
    }
    length_ = std::min(length, envelope::maxLength);
    curvature_ = angle / length_;
    straight_ = std::abs(angle) < .001;
    path_ = plan;
    gate_->store(true);
    began_ = Clock::now();
    coverage_credit_ = Clock::duration::zero();
    native_->setPlan(plan);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped & pose, const Twist & velocity,
      nav2_core::GoalChecker * checker) override
  {
    gate_->store(true);
    const auto now = Clock::now();
    require(withinDeadline(now), "Retreat action timeout");
    require(!path_.poses.empty() && pose.header.frame_id == path_.header.frame_id && fresh(pose.header.stamp, .25) &&
                dynamic_cast<aether_dwb_hot::HotGoalChecker *>(checker),
            "Invalid retreat path, frame, pose freshness or checker");
    Samples s;
    {
      std::unique_lock lock(mutex_);
      // The controller runs at 15 Hz and the Airy publishes at 10 Hz.
      // Reserve part of this tick for an imminent frame if the previous
      // one has little budget left. Release the sample lock while waiting.
      // Keep 20 ms for the sweep. If the scan still has that much
      // lifetime, process it immediately instead of aging it while idle.
      // Never block holding the costmap lock or extend freshness limits.
      const bool awaiting_coverage = coverage_wait_ && samples_.scan &&
        samples_.scan->header.stamp.sec > 0 && samples_.scan->header.stamp.nanosec < 1000000000 &&
        rclcpp::Time(samples_.scan->header.stamp).nanoseconds() <= missing_stamp_;
      if (samples_.scan && samples_.odom &&
          (!fresh(samples_.scan->header.stamp, .23) || awaiting_coverage) &&
          fresh(samples_.odom->header.stamp, .15)) {
        const auto previous = samples_.scan;
        auto until = now + std::chrono::milliseconds(46);
        if (coverage_wait_) {
          until = std::min(until, *coverage_wait_ + coverage_timeout);
        }
        scan_arrived_.wait_until(lock, until,
          [&] {return samples_.scan != previous;});
      }
      s = samples_;
    }
    const auto sampled = Clock::now();
    require(s.odom && s.scan && fresh(s.odom->header.stamp, .20) &&
                fresh(pose.header.stamp, .25) &&
                s.scan->header.stamp.sec > 0 && s.scan->header.stamp.nanosec < 1000000000 &&
                sampled - s.wheel_at < std::chrono::milliseconds(200) &&
                s.odom->child_frame_id == "base_link" && !s.odom->header.frame_id.empty() &&
                s.scan->header.frame_id == "lidar_link",
            "Retreat needs fresh odometry and rear scan");
    const auto & v = s.odom->twist.twist;
    const auto wheel = state(s.odom->pose.pose);
    const auto current = state(pose.pose);
    const auto origin = state(path_.poses.front().pose);
    const auto target = state(path_.poses.back().pose);
    const auto delta = local(origin, current);
    require(std::abs(v.linear.y) <= .015 && v.linear.x >= -retreat::speedLimit(length_) - .025 && v.linear.x <= .02 &&
                std::abs(v.angular.z) <= .24 && delta.x >= -length_ - .015 && delta.x <= .025 &&
                std::abs(delta.y) <= .035 + length_ * std::abs(curvature_ * length_) * .5 &&
                std::abs(delta.yaw) <= envelope::maxTurn + .09,
            "Retreat envelope exceeded");
    geometry_msgs::msg::TwistStamped zero;
    zero.header.stamp = clock_->now();
    zero.header.frame_id = "base_link";
    // Account for wheel travel while coasting to a stop as well as
    // during commanded motion. Never report success beyond the budget.
    if (moving_) {
      const auto dw = local(*start_, wheel), dm = local(initial_, current);
      travelled_ += norm(local(last_, wheel));
      last_ = wheel;
      const double max_offset = std::min(length_ + .005, envelope::maxLength);
      require(frame_ == s.odom->header.frame_id &&
                  travelled_ <= std::min(length_ + .01, envelope::maxLength) &&
                  norm(local(dm, dw)) <= .035 && std::abs(wrap(dw.yaw - dm.yaw)) <= .07 &&
                  norm(dw) <= max_offset && norm(dm) <= max_offset,
              "Retreat odometry mismatch or distance limit");
    }
    const auto stamp_ns = rclcpp::Time(s.scan->header.stamp).nanoseconds();
    const auto scanReady = [&]() {
      return fresh(s.scan->header.stamp, .25) &&
             Clock::now() - s.scan_at < std::chrono::milliseconds(250) &&
             (!scan_wait_ || stamp_ns > waiting_stamp_);
    };
    const auto waitForScan = [&](const char * stage) {
      const auto elapsed = Clock::now();
      const double age = (clock_->now().nanoseconds() - stamp_ns) * 1.e-9;
      // Only a zero command may be returned here. Reject future data
      // and prolonged loss outright, even on the first affected tick.
      require(age >= -.025 && age < .25 + .16, "Retreat scan missing or clock fault");
      if (!scan_wait_) {
        scan_wait_ = elapsed;
        RCLCPP_WARN(rclcpp::get_logger("ArcRetreat"),
          "Discarding retreat command at %s: scan %.1f ms, wheel %.1f ms, compute %.1f ms; holding zero",
          stage, age * 1000., (clock_->now().nanoseconds() -
          rclcpp::Time(s.odom->header.stamp).nanoseconds()) * 1.e-6,
          std::chrono::duration<double, std::milli>(elapsed - now).count());
      }
      require(elapsed - *scan_wait_ < std::chrono::milliseconds(160) &&
                  withinDeadline(elapsed), "Retreat scan did not recover");
      waiting_stamp_ = std::max(waiting_stamp_, stamp_ns);
      // A LiDAR gap does not invalidate fresh stationary wheel samples.
      // Motion always resets the full standstill interval.
      if (std::hypot(v.linear.x, v.linear.y) > .012 || std::abs(v.angular.z) > .04) {
        still_.reset();
      }
      // Until the first valid command, no rejected scan can establish a departure pose.
      if (!issued_) {
        moving_ = false;
        start_.reset();
      }
      zero.header.stamp = clock_->now();
      return zero;
    };
    require(!scan_wait_ || sampled - *scan_wait_ < std::chrono::milliseconds(160),
            "Retreat scan did not recover");
    if (!scanReady()) {return waitForScan("input");}
    if (coverage_wait_) {
      checkCoverageDeadline(sampled);
      // At 15 Hz the same incomplete 10 Hz scan can appear twice. It can
      // neither prove clear space nor advance the MPPI optimizer.
      if (stamp_ns <= missing_stamp_) {return zero;}
    }
    if (!moving_ || braking_)
    {
      scan_wait_.reset();
      if (std::hypot(v.linear.x, v.linear.y) > .012 || std::abs(v.angular.z) > .04)
      {
        still_.reset();
        return zero;
      }
      const auto stamp = rclcpp::Time(s.odom->header.stamp, clock_->get_clock_type());
      if (!still_ || stamp < *still_)
      {
        still_ = stamp;
        return zero;
      }
      if ((stamp - *still_).seconds() < .14)
      {
        return zero;
      }
      if (braking_)
      {
        const auto err = local(target, current);
        require(norm(err) <= .030 && std::abs(err.yaw) <= .15, "Retreat stopped off target");
        ShortExit::stopped(map_, current.x, current.y);
        gate_->store(false);
        return zero;
      }
      require(norm(delta) <= .025 && std::abs(delta.yaw) <= .06, "Stale retreat origin");
      start_ = wheel;
      initial_ = current;
      frame_ = s.odom->header.frame_id;
      trail_ = s.trail;
      if (trail_.size() < 3 || norm(local(wheel, trail_.back().second)) > .035 ||
          std::abs(local(wheel, trail_.back().second).yaw) > .08)
      {
        trail_.clear();
      }
      if (!trail_.empty())
      {
        seen_ = s.seen;
      }
      moving_ = true;
      travelled_ = 0.;
      last_ = wheel;
    }
    const auto dw = local(*start_, wheel), dm = local(initial_, current);
    const double budget = length_ - .005;
    const double progress = std::max({travelled_, norm(dm), norm(dw)});
    const double error = norm(local(target, current));
    // With lateral tracking error the path-length budget can run out
    // before the Euclidean error reaches 19 mm. Stop before creeping and
    // still enforce the original measured 30 mm / 0.15 rad final tolerance.
    if (error <= .019 || progress >= budget - .007)
    {
      braking_ = true;
      still_.reset();
      return zero;
    }
    native_->setPlan(path_);
    auto cmd = native_->computeVelocityCommands(pose, velocity, checker);
    auto & u = cmd.twist;
    require(std::isfinite(u.linear.x) && std::isfinite(u.angular.z) && u.linear.y == 0. &&
                u.linear.z == 0. && u.angular.x == 0. && u.angular.y == 0.,
            "Bad MPPI retreat velocity");
    const double remaining = std::min(budget - progress, error - .005);
    // Apply the same braking and acceleration limits to all retreat modes.
    const double limit = retreat::commandLimit(remaining, -v.linear.x, 1. / 15.);
    // Preserve enough time to turn at the requested curvature. MPPI
    // selects the actual command, subject to the measured braking budget.
    const double yaw_left = std::abs(local(current, target).yaw);
    const double curvature = std::max({std::abs(curvature_), 1.e-6,
      (yaw_left - .09) / std::max(.02, remaining)});
    const double speed = std::min(limit, .16 / curvature);
    u.linear.x = std::clamp(u.linear.x, -speed, 0.);
    const double cap = straight_ ? 0. : std::min(.16, -u.linear.x * 3.0);
    u.angular.z = std::clamp(u.angular.z, -cap, cap);
    if (u.linear.x >= -.001)
    {
      return zero;
    }
    tf2::Transform lidar, mount;
    try
    {
      const auto tf =
          tf_->lookupTransform(frame_, "lidar_link", rclcpp::Time(s.scan->header.stamp)).transform;
      tf2::fromMsg(tf, lidar);
      tf2::fromMsg(tf_->lookupTransform("base_link", "lidar_link",
        rclcpp::Time(s.scan->header.stamp)).transform, mount);
      require(mount.getOrigin().length() < 1. && std::abs(mount.getRotation().length2()-1.) < .01,
              "Invalid LiDAR mount");
      require(std::abs(lidar.getRotation().length2() - 1.) < .01, "Invalid LiDAR quaternion");
    }
    catch (const tf2::TransformException &)
    {
      throw nav2_core::ControllerTFError("Retreat scan transform missing");
    }
    tf2::Quaternion rotation;
    rotation.setRPY(0., 0., wheel.yaw);
    const tf2::Transform body(rotation, tf2::Vector3(wheel.x, wheel.y, 0.));
    const auto relative = body.inverseTimes(lidar);
    Visibility visible(shape_, *s.scan, relative, !require_low_coverage_, &mount);
    try
    {
      try {
        checkSweep(current, wheel, u, v, visible, *s.scan);
      } catch (const NeedAllRays &) {
        // A full ray traversal is expensive on the Airy. Release the
        // costmap mutex before doing it, then repeat every grid/hit check
        // against a single, current grid. Preserve the acquisition guard.
        Visibility full(shape_, *s.scan, relative, false, &mount);
        checkSweep(current, wheel, u, v, full, *s.scan);
      }
    }
    catch (const CoverageGap & gap)
    {
      // A short-lived hole is a zero command, never permission to coast on
      // an earlier scan. Recompute odometry, braking and the full sweep each tick.
      if (!coverage_wait_) {
        coverage_wait_ = Clock::now();
        RCLCPP_WARN(rclcpp::get_logger("ArcRetreat"),
          "Missing upper ray at x=%.4f y=%.4f scan=%d.%09u, holding zero",
          gap.x, gap.y, s.scan->header.stamp.sec, s.scan->header.stamp.nanosec);
      }
      missing_stamp_ = std::max(missing_stamp_, stamp_ns);
      checkCoverageDeadline(Clock::now());
      zero.header.stamp = clock_->now();
      return zero;
    }
    catch (const nav2_core::ControllerException & e)
    {
      // Only an unstarted maneuver may fall back to replanning in place.
      if (!issued_)
      {
        throw nav2_core::InvalidPath(e.what());
      }
      throw;
    }
    require(fresh(s.odom->header.stamp, .20) && fresh(pose.header.stamp, .25) &&
                Clock::now() - s.wheel_at < std::chrono::milliseconds(200) &&
                withinDeadline(Clock::now()),
            "Stale retreat pose, odometry or action timeout");
    if (!scanReady()) {return waitForScan("after sweep");}
    if (coverage_wait_) {
      checkCoverageDeadline(Clock::now());
      if (stamp_ns <= missing_stamp_) {return zero;}
      // Only a *new*, fully checked, fresh sweep can earn this time back.
      // Never extrapolate across the periodic missing Airy sector. The
      // continuous 210 ms gap limit and Nav2 progress check remain in force.
      coverage_credit_ = std::min<Clock::duration>(std::chrono::seconds(1),
        coverage_credit_ + (Clock::now() - *coverage_wait_));
      RCLCPP_INFO(rclcpp::get_logger("ArcRetreat"),
        "Full rear sweep verified after %.1f ms, new scan %d.%09u",
        std::chrono::duration<double,std::milli>(Clock::now()-*coverage_wait_).count(),
        s.scan->header.stamp.sec, s.scan->header.stamp.nanosec);
      coverage_wait_.reset();
    }
    scan_wait_.reset();
    still_.reset();
    issued_ = true;
    cmd.header = zero.header;
    {
      std::lock_guard lock(checked_->mutex);
      checked_->checked = cmd;
      checked_->checked->header.stamp = clock_->now();
    }
    return cmd;
  }

 private:
  void checkCoverageDeadline(Clock::time_point now) const
  {
    if (coverage_wait_ && now - *coverage_wait_ >= coverage_timeout) {
      // Only a maneuver that never issued motion can replan in place.
      if (!issued_) {throw nav2_core::InvalidPath("Rear or side ray coverage missing");}
      throw nav2_core::ControllerException("Rear or side ray coverage missing");
    }
  }
  bool fresh(const builtin_interfaces::msg::Time & stamp, double age) const
  {
    if (stamp.sec <= 0 || stamp.nanosec >= 1000000000)
    {
      return false;
    }
    const double dt = (clock_->now() - rclcpp::Time(stamp, clock_->get_clock_type())).seconds();
    return dt >= -.025 && dt <= age;
  }
  void clearHistory()
  {
    std::lock_guard lock(mutex_);
    samples_ = Samples{};
  }
  bool recentlyTraversed(const State & p) const
  {
    if (!reuse_ || trail_.empty())
    {
      return false;
    }
    const auto now = Clock::now();
    int count = 0;
    for (const auto & sample : seen_)
    {
      if (now - sample.when >= std::chrono::seconds(12))
      {
        continue;
      }
      const auto point = local(sample.pose, p);
      const auto bits = sample.rays->mask(point.x, point.y);
      if (bits & 4)
      {
        return false;
      }
      if (bits & 1)
      {
        ++count;
      }
    }
    if (count >= 2)
    {
      return true;
    }
    for (const auto & [when, q] : trail_)
    {
      if (now - when < std::chrono::seconds(12) && physical(shape_, local(q, p)))
      {
        return true;
      }
    }
    return false;
  }
  void checkSweep(const State & current, const State & wheel, const Twist & u,
                  const Twist & measured, const Visibility & visible, const Cloud & cloud)
  {
    const auto footprint = map_->getRobotFootprint();
    require(map_->isCurrent() && shape_.matches(footprint),
            "Retreat footprint mismatch or stale local costmap");
    // Never discard near hits as body returns using the old symmetric box.
    // Only the padded physical rectangle triggers a present-time raw stop.
    for (const auto & hit : visible.hits) {
      if (shape_.intrudes(hit.x, hit.y)) {
        RCLCPP_WARN(rclcpp::get_logger("ArcRetreat"),
          "Raw return in 30 mm guard x=%.4f y=%.4f scan=%d.%09u",
          hit.x, hit.y, cloud.header.stamp.sec, cloud.header.stamp.nanosec);
        throw nav2_core::ControllerException("Raw obstacle inside calibrated body guard");
      }
    }
    auto * grid = map_->getCostmap();
    std::unique_lock lock(*grid->getMutex());
    envelope::Window window(*grid, current, footprint);
    require(window.clear(current), "Retreat grid occupied or unknown");
    double support[3]{};
    const auto check = [&](const State & q, int index)
    {
      const auto world = transform(current, q);
      require(window.clear(world), "Retreat grid occupied or unknown");
      if (window.engaged()) {
        require(window.advance(world, support[index]), "Retreat not separating from front");
      }
      for (const auto & hit : visible.hits)
      {
        const auto p = local(q, hit);
        require(!shape_.intrudes(p.x, p.y), "Live obstacle in retreat sweep");
      }
      // Check all four moving edges, including the outside front corner.
      for (int side : {-1, 1})
      {
        const auto edge = [&](double x, double y)
        {
          const auto p = transform(q, {x, y, 0.});
          if (physical(shape_, p))
          {
            return;
          }
          const int mask = visible.mask(p.x, p.y);
          if (!(mask & 2) && visible.partial_rays) {throw NeedAllRays{};}
          if (!(mask & 2)) {throw CoverageGap{p.x, p.y};}
          // In strict mode only a verified recent track can cover a low-ray gap.
          if (require_low_coverage_ && (mask & 1) == 0)
          {
            require(recentlyTraversed(transform(wheel, p)),
                    "Unobserved retreat outside recent track");
          }
        };
        for (int i = 0; i <= 20; ++i)
        {
          edge(side > 0 ? shape_.nose : -shape_.tail,
               -shape_.starboard + (shape_.port + shape_.starboard) * i / 20.);
        }
        for (int i = 0; i <= 28; ++i)
        {
          edge(-shape_.tail + (shape_.nose + shape_.tail) * i / 28.,
               side > 0 ? shape_.port : -shape_.starboard);
        }
      }
    };
    // Check both the requested remaining path and a conservative stop arc.
    check({0., 0., 0.}, 0);
    const auto end = local(current, state(path_.poses.back().pose));
    const double d = norm(end);
    const auto full = arc(d, end.yaw);
    const double span = d + envelope::reserve;
    const double reach_max = retreat::stopDistance(std::max(-measured.linear.x, -u.linear.x)) +
                             envelope::reserve;
    const int steps = std::max(12, static_cast<int>(std::ceil(std::max(span, reach_max) / .012)));
    for (int i = 1; i <= steps; ++i)
    {
      const double t = static_cast<double>(i) / steps;
      // Always inspect the complete path and another 4 cm beyond its end.
      const double f = std::min(1., t * span / std::max(d, 1.e-8));
      const auto nominal = arc(d * f, end.yaw * f);
      const double extra = std::max(0., t * span - d);
      check({nominal.x + f * (end.x - full.x) - extra * std::cos(end.yaw),
             nominal.y + f * (end.y - full.y) - extra * std::sin(end.yaw), nominal.yaw}, 0);
      // Cover both the current motion and the next command until stopped.
      for (const auto * twist : {&measured, &u})
      {
        const double speed = std::max(0., -twist->linear.x);
        const double reach = retreat::stopDistance(speed) + envelope::reserve;
        const double time = sweepTime(reach, speed);
        check(arc(reach * t, twist->angular.z * t * time), twist == &measured ? 1 : 2);
      }
    }
  }
  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  std::shared_ptr<nav2_core::Controller> native_;
  body::Envelope shape_;
  std::shared_ptr<Map> map_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<std::atomic_bool> gate_;
  std::shared_ptr<aether_dwb_hot::ArcSample> checked_;
  rclcpp::Clock::SharedPtr clock_;
  rclcpp::Subscription<Cloud>::SharedPtr scan_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  std::mutex mutex_;
  std::condition_variable scan_arrived_;
  Samples samples_;
  decltype(Samples::trail) trail_;
  std::deque<Observed> seen_;
  Path path_;
  Clock::duration coverage_credit_{};
  Clock::time_point began_;
  bool withinDeadline(Clock::time_point now) const
  {
    return now - began_ < std::chrono::seconds(5) + coverage_credit_;
  }
  std::optional<Clock::time_point> scan_wait_;
  int64_t waiting_stamp_{0}, missing_stamp_{0};
  std::optional<Clock::time_point> coverage_wait_;
  std::optional<rclcpp::Time> still_;
  std::optional<State> start_;
  State initial_{}, last_{};
  std::string frame_;
  double travelled_{}, length_{}, curvature_{};
  bool require_low_coverage_{false};
  bool straight_{false}, issued_{false}, moving_{false}, braking_{false}, reuse_{false};
};
}  // namespace aether_mppi_planner
PLUGINLIB_EXPORT_CLASS(aether_mppi_planner::ArcRetreat, nav2_core::Controller)
