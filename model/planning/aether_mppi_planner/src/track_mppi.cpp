#include "far_sweep.hpp"
#include "aether_dwb_hot/track_body.hpp"
#include <array>
#include <cstring>
#include <sstream>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "ordered_path.hpp"
#include "retreat_limits.hpp"
#include <mutex>
#include <nav2_core/controller.hpp>
#include <nav2_costmap_2d/footprint_collision_checker.hpp>
#include <pluginlib/class_loader.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <aether_dwb_hot/controller_guard.hpp>
#include <aether_dwb_hot/hot_checkers.hpp>

namespace aether_mppi_planner
{
using Twist = geometry_msgs::msg::Twist;
using Map = nav2_costmap_2d::Costmap2DROS;

// Load the vendored plugin through its stable controller interface. Keep its
// optimizer alive across updates of the ordered, map-frame path window.
class TrackMppi final : public nav2_core::Controller, protected aether_dwb_hot::ControllerGuard
{
public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf, std::shared_ptr<Map> map) override
  {
    map_ = map;
    tf_ = tf;
    const auto node = parent.lock();
    if (!node) {throw std::runtime_error("Track controller node unavailable");}
    shape_ = aether_dwb_hot::body::configured(*node);
    raw_sub_ = node->create_subscription<Cloud>(
      "/lidar/points_raw", rclcpp::SensorDataQoS().keep_last(1),
      [this](Cloud::ConstSharedPtr msg) {
        std::lock_guard lock(raw_mutex_);
        raw_ = std::move(msg);
      });
    gate_ = aether_dwb_hot::maneuverGate(map);
    native_ = loader_.createSharedInstance("nav2_mppi_controller::MPPIController");
    native_->configure(parent, name, tf, map);
    clock_ = parent.lock()->get_clock();
    configureGuard(node, name, true);
  }

  void setPlan(const nav_msgs::msg::Path & plan) override
  {
    gate_->store(true);
    // A revalidated plan must not re-arm a completed pivot at the old
    // anchor, even during the first tick before translation is measurable.
    if (route_.set(plan)) {return;}
    const auto & start = plan.poses.front().pose.position;
    double rotation = 0.;
    const auto requested = route_.initialPivot(&rotation);
    const bool retreat = ShortExit::consume(map_, start.x, start.y);
    const bool turn_back = requested && std::abs(rotation) > 1.60;
    const bool continuing = pivot_ && requested &&
      std::hypot(start.x - anchor_.x, start.y - anchor_.y) < .035 &&
      std::abs(std::remainder(*requested - *pivot_, 2. * std::numbers::pi)) < .04;
    // Preserve the timeout across path refreshes. A new route must prove its
    // own initial pivot; never infer a turn from the goal bearing alone.
    if (continuing) {return;}
    pivot_.reset();
    short_approach_ = false;
    if (requested && (retreat || turn_back)) {
      pivot_ = requested;
      turn_back_ = turn_back;
      direction_ = std::copysign(1., rotation);
      short_approach_ = retreat && route_.remaining() <= .85;
      anchor_ = start;
      began_ = std::chrono::steady_clock::now();
      RCLCPP_INFO(rclcpp::get_logger("TrackMppi"),
        "Tracking explicit initial pivot %.3f rad at (%.3f, %.3f)", rotation, start.x, start.y);
    }
  }

  void activate() override {native_->activate(); activateGuard();}
  void deactivate() override {deactivateGuard(); native_->deactivate();}
  bool cancel() override {return native_->cancel();}
  void setSpeedLimit(const double & speed, const bool & percent) override
  {
    external_limit_.store(speed != 0.);
    native_->setSpeedLimit(speed, percent);
  }

  void reset() override
  {
    native_->reset();
    resetGuard();
    restarting_ = false;
    pivot_.reset();
    short_approach_ = false;
    route_ = OrderedPath{};
    gate_->store(false);
  }

  void cleanup() override
  {
    raw_sub_.reset();
    {std::lock_guard lock(raw_mutex_); raw_.reset();}
    tf_.reset();
    cleanupGuard();
    restarting_ = false;
    native_->cleanup();
    native_.reset();
    map_.reset();
    pivot_.reset();
    short_approach_ = false;
    route_ = OrderedPath{};
    gate_->store(false);
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    gate_->store(true);
    geometry_msgs::msg::Pose tolerance;
    Twist limits;
    if (!dynamic_cast<aether_dwb_hot::HotGoalChecker *>(checker) ||
      !checker->getTolerances(tolerance, limits))
    {
      throw nav2_core::ControllerException("TrackMppi requires a valid HotGoalChecker");
    }
    geometry_msgs::msg::TwistStamped cmd;
    bool reject_pivot = false;
    try {
      checkScan();
      updateRawGuard(pose);
      native_->setPlan(route_.window(pose));
      if (pivot_) {
        // Do not translate while the verified initial pivot is outstanding.
        const auto & p = pose.pose.position;
        double delta = std::remainder(*pivot_ - tf2::getYaw(pose.pose.orientation),
          2. * std::numbers::pi);
        // Resolve the +/-pi tie in the direction prescribed by the path.
        if (turn_back_ && direction_ * delta < -std::numbers::pi + .04) {
          delta += direction_ * 2. * std::numbers::pi;
        }
        const auto age = (clock_->now() - rclcpp::Time(pose.header.stamp, clock_->get_clock_type())).seconds();
        const auto elapsed = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - began_).count();
        const auto offset = std::hypot(p.x - anchor_.x, p.y - anchor_.y);
        const auto linear = std::hypot(velocity.linear.x, velocity.linear.y);
        const double angular = velocity.angular.z;
        const bool limited = external_limit_.load(), current = map_->isCurrent();
        const auto max_turn = turn_back_ ? std::numbers::pi + .045 : 1.8;
        const auto max_rate = turn_back_ ? 1.05 : .60;
        const auto timeout = turn_back_ ? 8. : 5.;
        // Pose/velocity may not have settled at a hand-off. NoValidControl
        // publishes zero and uses the existing Nav2 patience and stopped
        // scan confirmation. Never reset the pivot deadline on a retry.
        reject_pivot = true;
        const char * reason = nullptr;
        if (!std::isfinite(linear) || !std::isfinite(angular) || !std::isfinite(age)) {
          reason = "non-finite feedback";
        } else if (elapsed > timeout) {reason = "timeout";}
        else if (!(offset < .035)) {reason = "outside anchor";}
        else if (!(std::abs(delta) < max_turn)) {reason = "invalid remaining turn";}
        else {
          reject_pivot = false;
          if (limited) {reason = "external speed limit";}
          else if (!current) {reason = "costmap not current";}
          else if (age < -.025 || age > .25) {reason = "pose time";}
          else if (linear >= .025) {reason = "residual translation";}
          else if (std::abs(angular) > max_rate) {reason = "residual rotation";}
        }
        if (reason) {
          std::ostringstream detail;
          detail << "Initial pivot " << (reject_pivot ? "invalid: " : "holding zero: ") << reason
                 << " offset=" << offset << "/0.035 v=" << linear << "/0.025 w=" << angular
                 << "/" << max_rate << " remaining=" << delta << "/" << max_turn
                 << " age=" << age << "[-0.025,0.25] elapsed=" << elapsed << "/" << timeout
                 << " current=" << current << " limited=" << limited;
          throw nav2_core::NoValidControl(detail.str());
        }
        reject_pivot = true;  // A blocked turn remains a hard rejection.
        cmd.header.stamp = clock_->now();
        cmd.header.frame_id = map_->getBaseFrameID();
        if (std::abs(delta) > .045) {
          // Check the entire remaining turn and the actual stopping arc.
          Twist turn;
          turn.angular.z = delta / horizon;
          checkArc(pose.pose, turn);
          const double speed = std::min({turn_back_ ? .85 : .45, 1.35 * std::abs(delta),
            std::abs(velocity.angular.z) + .075});
          cmd.twist.angular.z = std::copysign(speed, delta);
        } else if (std::abs(velocity.angular.z) < .05) {
          pivot_.reset();
        }
      } else {
        cmd = native_->computeVelocityCommands(pose, velocity, checker);
      }
      auto & v = cmd.twist;
      if (!std::isfinite(v.linear.x) || !std::isfinite(v.angular.z) || v.linear.y != 0. ||
        v.linear.z != 0. || v.angular.x != 0. || v.angular.y != 0.)
      {
        throw nav2_core::NoValidControl("Invalid differential command");
      }
      // Savitzky-Golay smoothing can overshoot the sampler's velocity bounds.
      v.linear.x = std::clamp(v.linear.x, 0., forward_ceiling);
      v.angular.z = std::clamp(v.angular.z, -1.20, 1.20);
      // On a short post-pivot leg the constant-twist prediction can run
      // beyond the goal. Preserve the sampled curvature and reduce speed
      // before checking the full horizon. Never increase either component.
      if (short_approach_ && !pivot_ && v.linear.x > 0.) {
        const double distance = std::max(route_.remaining(), tolerance.position.x);
        const double scale = std::clamp(distance / (horizon * v.linear.x), 0., 1.);
        v.linear.x *= scale;
        v.angular.z *= scale;
      }
      checkArc(pose.pose, v);
      // The optimizer can accumulate a fast candidate during the stopped
      // clearance check. Ramp from measured speed on release, not from
      // those unexecuted commands. Check BOTH sweeps, never shorten the
      // original collision test to make an obstructed command legal.
      if (restarting_ && !pivot_ && v.linear.x > 0.) {
        if (!std::isfinite(velocity.linear.x)) {
          throw nav2_core::NoValidControl("Invalid measured speed on restart");
        }
        const double limit = std::max(0., velocity.linear.x) + restart_step;
        if (v.linear.x > limit) {
          v.angular.z *= limit / v.linear.x;
          v.linear.x = limit;
          checkArc(pose.pose, v);
        }
      }
      reject_pivot = false;
      if (clock_->now().nanoseconds() - raw_stamp_ > 250000000) {
        throw nav2_core::NoValidControl("Expired raw body scan after MPPI");
      }
    } catch (const nav2_core::NoValidControl & e) {
      restarting_ = true;
      blocked();
      // On startup a scan or its TF may arrive one tick after the path.
      // Nav2 commands zero for NoValidControl and retries within its bounded
      // failure_tolerance. Keep the pivot, including its original deadline.
      if (pivot_ && reject_pivot) {
        throw nav2_core::InvalidPath(std::string("Initial pivot rejected: ") + e.what());
      }
      throw;
    }
    checkResume(planar(cmd.twist), planar(velocity));
    if (restarting_ && cmd.twist.linear.x > 0. && velocity.linear.x + restart_step >= forward_ceiling) {
      restarting_ = false;
    }
    gate_->store(route_.remaining() > std::min(0.20, tolerance.position.x + 0.04));
    return cmd;
  }

private:
  using Cloud = sensor_msgs::msg::PointCloud2;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  aether_dwb_hot::body::Envelope shape_;
  std::mutex raw_mutex_;
  Cloud::ConstSharedPtr raw_;
  rclcpp::Subscription<Cloud>::SharedPtr raw_sub_;
  std::vector<tf2::Vector3> near_;
  int64_t raw_stamp_{};
  FarSweep far_;
  bool distant_only_{false};

  // Project fresh, unfiltered returns into the same fixed frame as the
  // command sweep. Account for motion between acquisition and this cycle.
  void updateRawGuard(const geometry_msgs::msg::PoseStamped & pose)
  {
    Cloud::ConstSharedPtr m;
    {std::lock_guard lock(raw_mutex_); m = raw_;}
    if (!m || m->header.frame_id != "lidar_link" || !m->width || !m->height ||
      m->is_bigendian || m->point_step < 12 || m->row_step != size_t(m->width) * m->point_step ||
      m->data.size() != size_t(m->height) * m->row_step ||
      pose.header.frame_id != map_->getGlobalFrameID()) {
      throw nav2_core::NoValidControl("Invalid raw body scan or frame");
    }
    const rclcpp::Time stamp(m->header.stamp, clock_->get_clock_type());
    raw_stamp_ = stamp.nanoseconds();
    const auto age = (clock_->now() - stamp).seconds();
    if (age < -.025 || age > .25) {
      throw nav2_core::NoValidControl("Stale raw body scan");
    }
    tf2::Transform sensor, base, mount;
    try {
      tf2::fromMsg(tf_->lookupTransform(pose.header.frame_id, m->header.frame_id, stamp).transform, sensor);
      tf2::fromMsg(pose.pose, base);
      tf2::fromMsg(tf_->lookupTransform(map_->getBaseFrameID(), m->header.frame_id, stamp).transform, mount);
    } catch (const tf2::TransformException &) {
      throw nav2_core::NoValidControl("Raw body scan transform unavailable");
    }
    const auto relative = base.inverseTimes(sensor);
    if (!(mount.getOrigin().length() < 1. && std::abs(mount.getRotation().length2()-1.) < .01 &&
          relative.getOrigin().length() < 1. && std::abs(relative.getRotation().length2()-1.) < .01)) {
      throw nav2_core::NoValidControl("Invalid raw body transform");
    }
    std::array<size_t, 3> offsets{};
    for (size_t i = 0; i < 3; ++i) {
      const auto it = std::find_if(m->fields.begin(), m->fields.end(), [&](const auto & field) {
        return field.name == std::string(1, "xyz"[i]) && field.count == 1 &&
          field.datatype == sensor_msgs::msg::PointField::FLOAT32 && field.offset <= m->point_step - 4;
      });
      if (it == m->fields.end()) {throw nav2_core::NoValidControl("Missing raw body XYZ");}
      offsets[i] = it->offset;
    }
    near_.clear();
    const auto & origin = relative.getOrigin();
    far_.reset(origin.x(), origin.y(), origin.z());
    distant_only_ = true;
    bool valid = false;
    for (size_t k = 0; k < m->data.size(); k += m->point_step) {
      float a[3];
      for (size_t i = 0; i < 3; ++i) {std::memcpy(&a[i], &m->data[k+offsets[i]], 4);}
      const tf2::Vector3 v(a[0], a[1], a[2]);
      const double d = v.length2();
      if (!aether_dwb_hot::body::usableReturn(d)) {continue;}
      valid = true;
      // Preserve the local endpoint checks. Outside the original window
      // a return supplies visibility along the ray, never a nearby hit.
      if (d > 8. * 8.) {
        if (distant_only_) {
          const auto ray = relative.getBasis() * v;
          far_.observe(ray.x(), ray.y(), ray.z());
        }
        continue;
      }
      distant_only_ = false;
      if (d > 5.) {continue;}
      const auto sampled = mount * v;
      if (sampled.z() >= .05 && sampled.z() <= .50 &&
          shape_.intrudes(sampled.x(),sampled.y())) {
        throw nav2_core::NoValidControl("Raw body guard intrusion at scan time");
      }
      const auto hit = relative * v;
      if (hit.z() < .05 || hit.z() > .50) {continue;}
      if (shape_.intrudes(hit.x(),hit.y())) {
        throw nav2_core::NoValidControl("Raw obstacle inside calibrated body guard");
      }
      if (hit.x()*hit.x()+hit.y()*hit.y() <= 1.1*1.1) {near_.push_back(sensor * v);}
    }
    if (!valid) {throw nav2_core::NoValidControl("Empty raw body scan");}
  }

  // Check the actual filtered command, including the corners during rotation.
  // MPPI scores predicted sequences, not this constant-twist stopping envelope.
  void checkArc(const geometry_msgs::msg::Pose & pose, const Twist & v)
  {
    auto * grid = map_->getCostmap();
    const auto footprint = map_->getRobotFootprint();
    std::unique_lock lock(*grid->getMutex());
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *> check(grid);
    const double yaw = tf2::getYaw(pose.orientation);
    if (!std::isfinite(yaw) || !shape_.matches(footprint)) {
      throw nav2_core::NoValidControl("Invalid heading or footprint");
    }
    double radius = 0.;
    for (const auto & pt : footprint) {radius = std::max(radius, std::hypot(pt.x, pt.y));}
    const double rate = v.linear.x + radius * std::abs(v.angular.z);
    const int steps = std::max(1, static_cast<int>(std::ceil(
      horizon * rate / (grid->getResolution() * 0.5))));
    for (int i = 0; i <= steps; ++i) {
      const double t = horizon * i / steps;
      const double half = 0.5 * t * v.angular.z;
      const double d = t * v.linear.x * (std::abs(half) < 1e-6 ? 1. : std::sin(half) / half);
      const double x = pose.position.x + d * std::cos(yaw + half);
      const double y = pose.position.y + d * std::sin(yaw + half);
      const double ca = std::cos(yaw + 2. * half), sa = std::sin(yaw + 2. * half);
      if (distant_only_ && i > 0 &&
        !far_.covers(shape_, d * std::cos(half), d * std::sin(half), 2. * half))
      {
        throw nav2_core::NoValidControl("Distant returns do not cover command sweep");
      }
      for (const auto & hit : near_) {
        const double dx = hit.x() - x, dy = hit.y() - y;
        if (shape_.intrudes(ca * dx + sa * dy, ca * dy - sa * dx)) {
          throw nav2_core::NoValidControl("Raw obstacle in forward command sweep");
        }
      }
      unsigned int mx, my;
      if (!grid->worldToMap(x, y, mx, my) ||
        grid->getCost(mx, my) >= nav2_costmap_2d::LETHAL_OBSTACLE ||
        check.footprintCostAtPose(x, y, yaw + 2. * half, footprint) >= nav2_costmap_2d::LETHAL_OBSTACLE)
      {
        throw nav2_core::NoValidControl("Filtered MPPI arc blocked");
      }
    }
  }

  static nav_2d_msgs::msg::Twist2D planar(const Twist & v)
  {
    nav_2d_msgs::msg::Twist2D out;
    out.x = v.linear.x;
    out.y = v.linear.y;
    out.theta = v.angular.z;
    return out;
  }

  pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
  std::shared_ptr<nav2_core::Controller> native_;
  std::shared_ptr<Map> map_;
  std::shared_ptr<std::atomic_bool> gate_;
  OrderedPath route_;
  rclcpp::Clock::SharedPtr clock_;
  static constexpr double horizon = 1.5;
  static constexpr double forward_ceiling = .40;
  static constexpr double restart_step = .50 / 15.;  // FollowPath.ax_max / controller_frequency
  bool short_approach_ = false, turn_back_ = false;
  bool restarting_ = false;
  double direction_ = 1.;
  std::optional<double> pivot_;
  geometry_msgs::msg::Point anchor_;
  std::chrono::steady_clock::time_point began_;
  std::atomic_bool external_limit_{false};
};
}
PLUGINLIB_EXPORT_CLASS(aether_mppi_planner::TrackMppi, nav2_core::Controller)
