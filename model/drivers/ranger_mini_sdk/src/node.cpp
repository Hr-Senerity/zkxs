#include "ranger_mini_sdk/arbiter_compat.hpp"
#include "ranger_mini_sdk/socket.hpp"
#include "ranger_mini_sdk/battery.hpp"
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <zkxs_velocity_arbiter/msg/arbiter_status.hpp>
#include <zkxs_velocity_arbiter/msg/drive_safety.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <random>

namespace rm3 {
using Safety=zkxs_velocity_arbiter::msg::DriveSafety;
using Status=zkxs_velocity_arbiter::msg::ArbiterStatus;
using Velocity=geometry_msgs::msg::TwistStamped;
using Diag=diagnostic_msgs::msg::DiagnosticArray;
using Odom=nav_msgs::msg::Odometry;
using Trigger=std_srvs::srv::Trigger;
using namespace std::chrono_literals;
Time mono() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
Time stamp(const builtin_interfaces::msg::Time &v) {
  return v.sec<0 || v.nanosec>=1000000000 ? 0 : Time(v.sec)*1000000000+v.nanosec;
}
class Driver final:public rclcpp::Node {
  Config cfg_;
  Bus bus_;
  std::optional<Controller> ctl_;
  std::optional<BatteryEstimate> battery_;
  State state_;
  Grant grant_;
  bool soft_locked_{};
  Command cmd_;
  using Reference = sensor_msgs::msg::TimeReference;
  Origin origin_;
  rclcpp::Subscription<Reference>::SharedPtr origin_sub_;
  bool usable_seen_{}, loss_seen_{}, fault_seen_{}, link_loss_seen_{};
  bool last_report_usable_{}, last_wheels_{}, last_online_{};
  uint64_t vetoes_{};
  Pose pose_;
  int body_=-1,remote_button_=-1;
  bool body_only_{}, circuit_verified_{}, feedback_interrupted_{};
  bool tx_{}, approved_{}, broken_{}, interrupted_{}, slip_{}, estop_seen_{};
  uint64_t instance_{}, dropped_{}, sent_{};
  Time last_wheel_ros_{}, last_wheel_{}, last_diag_{}, last_safety_{}, last_poll_{}, last_sys_{};
  Time startup_{}, compared_motion_{}, compared_wheel_{};
  std::optional<Comparison> comparison_;
  uint64_t pairs_{};
  double peak_linear_{},peak_spin_{};
  const char *reason_="startup";
  rclcpp::Subscription<Status>::SharedPtr status_;
  rclcpp::Subscription<Velocity>::SharedPtr command_;
  rclcpp::Publisher<Safety>::SharedPtr safety_;
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  rclcpp::Publisher<Diag>::SharedPtr diagnostic_;
  rclcpp::Service<Trigger>::SharedPtr acquire_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::ifstream replay_;
  Time replay_start_{}, next_ns_{};
  Frame next_{};
  bool pending_{};
  template<class T> T param(const char *name,T value) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.read_only=true;
    return declare_parameter<T>(name,value,d);
  }
  void load() {
    cfg_.front=param("front_axle_offset_m",cfg_.front);
    cfg_.rear=param("rear_axle_offset_m",cfg_.rear);
    cfg_.track=param("wheel_track_m",cfg_.track);
    cfg_.radius=param("wheel_radius_m",cfg_.radius);
    cfg_.forward=param("max_forward_mps",cfg_.forward);
    cfg_.reverse=param("max_reverse_mps",cfg_.reverse);
    cfg_.yaw=param("max_yaw_rad_s",cfg_.yaw);
    cfg_.rpm=param("max_wheel_rpm",cfg_.rpm);
    cfg_.stop=param("standstill_wheel_rad_s",.05)*cfg_.radius;
    cfg_.switch_wheel_tolerance=param("switch_wheel_tolerance_mps",cfg_.stop);
    cfg_.nav_track_small_corrections=param("nav_track_small_corrections",false);
    cfg_.deadband=param("odom_wheel_deadband_mps",cfg_.deadband);
    cfg_.residual=param("max_residual_mps",cfg_.residual);
    cfg_.max_angle=param("max_inner_rad",cfg_.max_angle);
    cfg_.min_radius=param("min_turn_radius_m",cfg_.min_radius);
    cfg_.steer_rate=param("max_steer_rate_rad_s",cfg_.steer_rate);
    cfg_.tolerance=param("steer_tolerance_rad",cfg_.tolerance);
    cfg_.linear_off=param("cmd_linear_off_mps",cfg_.linear_off);
    cfg_.linear_on=param("cmd_linear_on_mps",cfg_.linear_on);
    cfg_.yaw_off=param("cmd_yaw_off_rad_s",cfg_.yaw_off);
    cfg_.yaw_on=param("cmd_yaw_on_rad_s",cfg_.yaw_on);
    cfg_.dlc=param("mode_dlc",1);
    const auto speeds=param("speed_channels",std::vector<int64_t>(cfg_.speed_map.begin(),cfg_.speed_map.end()));
    const auto angles=param("angle_channels",std::vector<int64_t>(cfg_.angle_map.begin(),cfg_.angle_map.end()));
    const auto zeros=param("angle_zero_rad",std::vector<double>(4,0.));
    if(speeds.size()!=4 || angles.size()!=4 || zeros.size()!=4)
      throw std::invalid_argument("four wheel channels required");
    for(int i=0;i<4;++i) {
      if(speeds[i]<-4 || speeds[i]>4 || angles[i]<-4 || angles[i]>4)
        throw std::invalid_argument("invalid channel");
      cfg_.speed_map[i]=speeds[i];cfg_.angle_map[i]=angles[i];cfg_.angle_zero[i]=zeros[i];
    }
    body_=param("body_estop_configured",-1);
    remote_button_=param("remote_estop_button_configured",-1);
    if (remote_button_ < -1 || remote_button_ > 1)
      throw std::invalid_argument("invalid remote_estop_button_configured");
    const auto type=param("chassis_type",std::string("four_wheel_steering"));
    const std::vector<std::string> modes{"steering","pivot"};
    const auto enabled=param("control_modes",modes);
    if(param("base_frame",std::string("base_link"))!="base_link" ||
       param("odom_frame",std::string("odom"))!="odom" || body_<-1 || body_>1)
      throw std::invalid_argument("invalid frames or estop configuration");
    auto mv=param("battery_curve_mv",std::vector<int64_t>{});
    auto pct=param("battery_curve_pct",std::vector<int64_t>{});
    battery_.emplace(mv,pct);
    ctl_.emplace(cfg_);
    const bool vehicle=param("vehicle_verified",false);
    const bool safety=param("safety_verified",false);
    body_only_=param("rm3_body_only",false);
    if(body_only_ && (body_!=1 || remote_button_!=0 || type!="four_wheel_steering"))
      throw std::invalid_argument("RM3 requires one installed body stop and no remote stop");
    // The existing safety sign-off must cover the 0x211 latch and fault-clear behavior.
    circuit_verified_=bridge::control_interface && body_only_ && safety;
    const bool calibrated=param("calibration_verified",false);
    approved_=vehicle && safety && calibrated && body_>=0 &&
      type=="four_wheel_steering" && enabled==modes;
    tx_=param("enable_tx",false);
    if constexpr (!bridge::control_interface) {
      if(tx_) throw std::invalid_argument(
        "TX refused: missing RM3 arbiter extensions (feedback only)");
      RCLCPP_INFO(get_logger(),"Standard arbiter interface: RM3 feedback only, CAN TX disabled");
    }
    const auto trace=param("replay_file",std::string{});
    const auto device=param("can_interface",std::string("can0"));
    if(tx_ && (!approved_ || !trace.empty() || get_parameter("use_sim_time").as_bool()))
      throw std::invalid_argument("TX refused: incomplete profile, simulated clock or replay");
#ifdef RM3_OFFLINE_ONLY
    if (tx_ && device!="vcan_test") throw std::invalid_argument("offline test build");
#endif
    if (!trace.empty()) {
      replay_.open(trace);
      if (!replay_) throw std::runtime_error("cannot read replay file");
      replay_start_=mono();
      read_next();
    } else bus_.open(device,tx_);
    std::random_device rd;
    do {instance_=(uint64_t(rd())<<32)|rd();} while(!instance_);
  }
  void read_next() {
    std::string bytes;
    Time t;
    unsigned id;
    pending_=false;
    if(!(replay_>>std::dec>>t)) {
      if(replay_.eof()) return;
      throw std::runtime_error("invalid replay timestamp");
    }
    if(!(replay_>>std::hex>>id>>bytes) || t<next_ns_ || bytes.size()>16 || bytes.size()%2 ||
       bytes.find_first_not_of("0123456789abcdefABCDEF")!=std::string::npos)
      throw std::runtime_error("invalid replay: expected relative_ns hex_id hex_data");
    next_ns_=t;next_={id,uint8_t(bytes.size()/2),{}};
    for(size_t i=0;i<bytes.size();i+=2) next_.data[i/2]=std::stoul(bytes.substr(i,2),nullptr,16);
    pending_=true;
  }
  void inhibit(bool feedback_fault=true) {
    // A revoked lease must halt all motion, but cannot itself invalidate the
    // hardware feedback required to confirm standstill and request a manual reset.
    feedback_interrupted_|=feedback_fault;
    interrupted_=true;last_wheel_=0;
    ctl_->revoke(grant_.epoch,state_.estop()?"estop":"feedback or authorization interrupted",mono());
    cmd_={};
  }
  void receive() {
    for(int j=0;j<128;++j) {
      Time age=0;Frame f;
      const Time frame_ns=next_ns_;
      if(replay_start_) {
        const auto elapsed=mono()-replay_start_;
        if (!pending_ || elapsed<next_ns_) return;
        age=elapsed-next_ns_;f=next_;read_next();
      } else {
        int n=bus_.read(f,age);
        if (!n) return;
        if (n<0) {++dropped_;halt();inhibit();state_={};continue;}
      }
      const auto t=mono();
      // Preserve the recorded time, even if reading the next line was delayed.
      const Time at=replay_start_ ? replay_start_+frame_ns : t-age;
      const auto prior_control=state_.control;
      if(!recent(t,at) || !state_.receive(f,at,cfg_)) {
        ++dropped_;halt();inhibit();state_={};continue;
      }
      if(f.id==0x211) {
        estop_seen_|=state_.estop();
        // A link loss is a fault, never evidence of a physical stop-button position.
        link_loss_seen_|=(state_.faults & 0x04u)!=0;
        fault_seen_|=state_.faults!=0 || state_.system!=0;
        if(!recent(t,last_sys_)) battery_->reset();
        battery_->observe(state_.mv,state_.mv>0);
        last_sys_=state_.sys_at;
      }
      if(state_.estop() || state_.faults || state_.system!=0 || state_.control!=1) {
        if (tx_) inhibit(state_.estop() || state_.faults || state_.system!=0 ||
          (state_.control!=0 && state_.control!=3) || prior_control!=state_.control);
      }
      ctl_->observe(state_,t);
    }
    ++dropped_;halt();inhibit();state_={};
  }
  void compare(Time t,const std::optional<Twist> &v) {
    if (!v || !state_.sound(t) || state_.changing || interrupted_) {
      comparison_.reset();
      return;
    }
    // Each measurement can be used at most once. Never reuse a stale residual.
    if(comparison_ && (!recent(t,compared_motion_) || !recent(t,compared_wheel_) ||
        state_.mode!=comparison_->mode)) comparison_.reset();
    if(state_.motion_at<=compared_motion_ || state_.wheels_at<=compared_wheel_) return;
    comparison_=compare_feedback(state_,*v,t);
    if(!comparison_) return;
    compared_motion_=state_.motion_at;
    compared_wheel_=state_.wheels_at;
    ++pairs_;
    auto &peak=comparison_->mode==Mode::pivot?peak_spin_:peak_linear_;
    peak=std::max(peak,std::abs(comparison_->difference));
  }
  void fill_estop_sources(Safety &m) const {
    m.body_estop_config_known=body_>=0;
    m.body_estop_configured=body_==1;
    m.remote_estop_valid=false;
    m.remote_estop=false;
    if(!body_only_) return;
    m.chassis_type="four_wheel_steering";
    // A single stop circuit is a latched status. It says nothing about button travel.
    // Never infer CLEAR from inventory, stale data, an unrelated fault or a link failure.
    m.body_estop_valid=circuit_verified_ && m.board_online && m.state_fresh &&
      m.chassis_fault_valid && (m.emergency_stop || (!m.chassis_fault && !link_loss_seen_));
    m.body_estop=m.body_estop_valid && m.emergency_stop;
  }
  bool sources_known(const Safety &m) const {
    return bridge::sources_known(m,body_only_);
  }
  bool control_feedback_ready(Time t) const {
    return circuit_verified_ && approved_ && tx_ && !broken_ && !loss_seen_ &&
      !feedback_interrupted_ && !fault_seen_ && !link_loss_seen_ && !estop_seen_ &&
      !slip_ && !ctl_->blocked() && state_.usable(t) && state_.sound(t);
  }
  template<class Drive>
  void fill_mode_feedback(Drive &m,Time t) const {
    if constexpr (bridge::control_interface) {
      m.mode_handshake_version=1;
      m.current_control_mode=static_cast<uint8_t>(state_.mode);
      m.target_control_mode=static_cast<uint8_t>(ctl_->requested_mode());
      m.mode_switching=state_.changing || ctl_->preparing();
      m.steering_aligned=ctl_->aligned(state_,ctl_->requested_mode());
      m.mode_ready=control_feedback_ready(t) && m.healthy && m.automatic_mode &&
        !m.mode_switching && ctl_->prepared_epoch() && ctl_->prepared_epoch()==grant_.epoch &&
        grant_.source==3 && grant_.valid() && state_.mode==ctl_->requested_mode() &&
        (state_.mode!=Mode::pivot || m.steering_aligned);
      m.mode_authorization_epoch=m.mode_ready?ctl_->prepared_epoch():0;
    }
  }
  void report(Time t,Time ros) {
    const bool fresh=state_.usable(t) && !broken_ && !loss_seen_;
    const bool live=tx_ && approved_ && !broken_;
    const bool fault=state_.faults || state_.system!=0 || fault_seen_;
    Safety m{};
    m.stamp=rclcpp::Time(std::max<Time>(0,ros-(fresh?t-state_.oldest_required():0)));
    m.board_feedback=true;
    m.board_online=recent(t,state_.sys_at,3000*ms) && !broken_;
    m.state_fresh=fresh;
    m.mode_valid=fresh && (state_.control==0 || state_.control==1 || state_.control==3);
    m.parking_mode=m.mode_valid && state_.mode==Mode::park;
    m.automatic_mode=m.mode_valid && state_.control==1 && !m.parking_mode;
    m.standstill_valid=!broken_ && recent(t,state_.wheels_at,motion_budget);
    m.standstill=m.standstill_valid && state_.still(t,cfg_);
    m.emergency_stop=state_.estop() || estop_seen_;
    m.chassis_fault_valid=!broken_ && recent(t,state_.sys_at);
    m.chassis_fault=(m.chassis_fault_valid && fault) || slip_ || (!body_only_ && ctl_->blocked());
    fill_estop_sources(m);
    m.healthy=live && fresh && m.mode_valid && sources_known(m) && !m.emergency_stop &&
      !(body_only_ ? feedback_interrupted_ : interrupted_) &&
      !m.chassis_fault && !ctl_->blocked() && state_.sound(t);
    if(live && fresh && m.mode_valid && sources_known(m)) {
      m.driver_instance=instance_;m.chassis_type="four_wheel_steering";
      m.control_modes={"steering","pivot"};
      fill_mode_feedback(m,t);
    }
    last_report_usable_=m.state_fresh;
    last_wheels_=m.standstill_valid;
    last_online_=m.board_online;
    safety_->publish(m);
    estop_seen_=false;
    if (recent(t,last_diag_,1000*ms)) return;
    last_diag_=t;
    Diag d;d.header.stamp=now();
    auto &s=d.status.emplace_back();
    s.hardware_id="ranger_mini_v3";s.name="ranger_mini_sdk/can";
    s.level=broken_ || !fresh || fault || slip_ || ctl_->blocked()?2:(m.healthy?0:1);
    s.message=broken_?"transport fault":(!fresh?"missing feedback":
      (live && !sources_known(m)?"unverified emergency stop sources":reason_));
    auto add=[&](auto key,auto value){auto &kv=s.values.emplace_back();kv.key=key;kv.value=std::to_string(value);};
    const auto &log=ctl_->switch_log();
    if (ctl_->blocked() && fresh && !fault && !slip_) s.message="local mode switch inhibited";
    add("standstill_wheel_mps",cfg_.stop);
    add("switch_wheel_tolerance_mps",cfg_.switch_wheel_tolerance);
    const auto &steering=ctl_->steering_stats();
    add("nav_track_small_corrections",cfg_.nav_track_small_corrections);
    add("nav_steer_requests",steering.requests);
    add("nav_slew_zero",steering.slew_zero);
    add("nav_alignment_zero",steering.alignment_zero);
    add("nav_small_corrections",steering.tracked);
    add("nav_unpaired_stops",steering.unpaired_stops);
    add("switch_inhibited",ctl_->blocked());add("settled_aborts",log.settled_aborts);
    add("switch_requests",log.requests);add("switch_confirmed",log.confirmed);
    add("switch_timeouts",log.timeouts);add("switch_aborted",log.aborted);
    add("switch_target",int(log.target));
    add("switch_elapsed_ms",(log.started && log.started+log.elapsed<=t &&
        log.requests>log.confirmed+log.aborted+log.timeouts?t-log.started:log.elapsed)/ms);
    auto &result=s.values.emplace_back();
    result.key="switch_result";result.value=log.result;
    add("feedback_pairs",pairs_);
    add("feedback_valid",bool(comparison_));
    if (comparison_) {
      add("feedback_skew_ms",comparison_->skew*1.e-6);
      add(comparison_->mode==Mode::steer?"feedback_delta_mps":"feedback_delta_rad_s",comparison_->difference);
    }
    add("peak_delta_mps",peak_linear_);add("peak_delta_rad_s",peak_spin_);
    add("fault_code",state_.faults);add("control",state_.control);add("mode",int(state_.mode));
    add("changing",state_.changing);add("discarded",dropped_);add("tx_frames",sent_);
    add("rx_only",!tx_);add("odometry_rejected",slip_);
    add("estop_sources_known",sources_known(m));
    add("protocol_fresh",state_.fresh(t) && !broken_);
    add("feedback_usable",fresh);
    add("control_feedback_budget_ms",motion_budget/ms);
    add("feedback_vetoes",vetoes_);
    add("aggregate_estop_observed",m.emergency_stop);
    add("remote_link_fault_observed",link_loss_seen_ || bool(state_.faults & 0x04u));
    add("source_time_paired",origin_.matches(grant_) && grant_.stamp==cmd_.stamp);
    {auto &kv=s.values.emplace_back();kv.key="estop_evidence";
      kv.value=circuit_verified_?"rm3_body_latch":"aggregate_only";}
    add("rm3_body_only",body_only_);
    add("rm3_control_interface",bridge::control_interface);
    // Physical inventory cannot supply validity for the upstream safety protocol.
    add("body_estop_configured",body_);
    add("remote_estop_button_configured",remote_button_);
    add("body_estop_valid",m.body_estop_valid);
    add("remote_estop_valid",m.remote_estop_valid);
    auto age=[&](auto k,Time v){add(k,v?(t-v)/ms:-1);};
    age("system_age_ms",state_.sys_at);age("speed_age_ms",state_.wheels_at);
    age("angle_age_ms",state_.angles_at);age("mode_age_ms",state_.mode_at);age("motion_age_ms",state_.motion_at);
    if(recent(t,state_.mode_at)) add("drive_mode",int(state_.drive_mode));
    if(recent(t,state_.sys_at)) {
      add("aggregate_estop",state_.estop());
      add("remote_link_loss",bool(state_.faults & 0x04u));
    }
    // Mapped wheel observations for commissioning. Never substitute zero for missing feedback.
    const char *wheel[]={"fl","fr","rl","rr"};
    for(int i=0;i<4;++i) {
      if(log.aborted) add(std::string(wheel[i])+"_last_wheel_abort_mps",log.abort_speed[i]);
      if(recent(t,state_.wheels_at)) add(std::string(wheel[i])+"_speed_mps",state_.speed[i]);
      if(recent(t,state_.angles_at)) add(std::string(wheel[i])+"_angle_rad",state_.angle[i]);
    }
    add("battery_curve_configured",battery_->configured());
    if (!broken_ && recent(t,state_.sys_at) && state_.mv) {
      add("battery_mv",state_.mv);
      if(auto pct=battery_->take_percent()) add("battery_curve_check_pct",*pct);
    } else battery_->reset();
    const bool bms_fresh=recent(t,state_.battery_at,bms_timeout);
    const auto pct=bms_percent(state_,t,s.level<2);
    add("battery_pct_valid",pct.has_value());
    if(pct) add("battery_pct",*pct);
    add("bms_fresh",bms_fresh);
    if(state_.battery_at) age("bms_age_ms",state_.battery_at);
    if(bms_fresh) {
      if(state_.soc>=0) add("bms_soc",state_.soc);
      if(state_.soh>=0) add("bms_soh",state_.soh);
      if(state_.bms_mv) add("bms_mv",state_.bms_mv);
      add("bms_current_ma",state_.bms_current_ma);
      add("bms_temperature_c",state_.bms_temperature_deci_c/10.0);
    }
    diagnostic_->publish(d);
  }
  void odometry(Time t,Time ros,const Twist &v) {
    const Time at=state_.wheels_at;
    if (at==last_wheel_) return;
    if (last_wheel_ && at>last_wheel_ && ros>last_wheel_ros_ && ros-last_wheel_ros_<timeout) pose_=integrate(pose_,v,(at-last_wheel_)*1e-9);
    last_wheel_=at;last_wheel_ros_=ros;
    Odom m;
    m.header.stamp=rclcpp::Time(std::max<Time>(0,ros-(t-at)));
    m.header.frame_id="odom";m.child_frame_id="base_link";
    auto &p=m.pose.pose;
    p.position.x=pose_.x;p.position.y=pose_.y;
    p.orientation.z=std::sin(pose_.yaw/2);p.orientation.w=std::cos(pose_.yaw/2);
    m.twist.twist.linear.x=v.vx;m.twist.twist.linear.y=v.vy;m.twist.twist.angular.z=v.wz;
    for (int i:{0,7,14,21,28,35}) m.pose.covariance[i]=m.twist.covariance[i]=(i>=14 && i<=28)?1e6:1.;
    geometry_msgs::msg::TransformStamped tf;
    tf.header=m.header;tf.child_frame_id=m.child_frame_id;
    tf.transform.translation.x=pose_.x;tf.transform.translation.y=pose_.y;
    tf.transform.rotation=p.orientation;
    odom_->publish(m);tf_->sendTransform(tf);
  }
  void halt() noexcept {
    if(tx_ && state_.control==1) try {bus_.send(encode({}));} catch(...) {}
  }
  void poll() {
    try {
      // As in track_sdk, expire the old stream BEFORE draining queued data.
      // Hold this interruption for one published sample even if a new frame repairs the gap.
      loss_seen_=usable_seen_ && !state_.usable(mono());
      if(!broken_) receive();
      Time t=mono(),ros=now().nanoseconds();
      loss_seen_|=usable_seen_ && (!state_.usable(t) || broken_);
      if(loss_seen_ || (last_poll_ && !recent(t,last_poll_,motion_budget))) {
        loss_seen_=true;
        ++vetoes_;
        inhibit();
      }
      usable_seen_=!broken_ && state_.usable(t);
      last_poll_=t;
      auto v=state_.fresh(t)?forward(state_,cfg_):std::nullopt;
      compare(t,v);
      slip_=state_.fresh(t) && !v;
      if(!v || state_.changing || broken_) last_wheel_=0;
      if(slip_ || (tx_ && get_parameter("use_sim_time").as_bool())) inhibit();
      if(tx_ && !broken_) {
#ifndef RM3_OFFLINE_ONLY
        // A grant cannot substitute for board feedback. The separate controller
        // fixture exercises the wire protocol on vcan_test only.
        if (ctl_->blocked()) {
          const bool locked=soft_locked_ && grant_.stamp>startup_ &&
            recent(ros,grant_.stamp,motion_budget) && recent(t,grant_.received,motion_budget) &&
            !slip_ && !feedback_interrupted_ && !loss_seen_ && !estop_seen_ &&
            !fault_seen_ && !link_loss_seen_ && body_only_ && approved_ && circuit_verified_;
          if (ctl_->settle_abort(state_,t,locked,grant_.epoch)) {
            cmd_={};origin_={};
            RCLCPP_WARN(get_logger(),"Switch aborted. Standstill confirmed under soft stop. Manual reset required.");
          }
        }
        if (!control_feedback_ready(t)) grant_.healthy=false;
#endif
        auto a=ctl_->step_guarded(state_,cmd_,grant_,origin_,t,ros);
        reason_=a.reason;
        if(a.frame.id) {bus_.send(a.frame);++sent_;}
        else if(interrupted_) halt();
      } else reason_=replay_start_?"offline replay":"listen only";
      // Never wait for the 20 ms periodic publication when a control input changes validity.
      const bool edge=last_report_usable_!=(usable_seen_ && !loss_seen_) ||
          last_wheels_!=(!broken_ && recent(t,state_.wheels_at,motion_budget)) ||
          last_online_!=(!broken_ && recent(t,state_.sys_at,3000*ms));
      if(edge || interrupted_ || estop_seen_ || fault_seen_ || !recent(t,last_safety_,20*ms)) {
        report(t,ros);last_safety_=t;
      }
      if(v && !broken_ && !state_.changing && !interrupted_) odometry(t,ros,*v);
      feedback_interrupted_=interrupted_=fault_seen_=link_loss_seen_=loss_seen_=false;
    } catch(const std::exception &e) {
      halt();inhibit();broken_=true;
      RCLCPP_ERROR(get_logger(),"latched transport failure: %s",e.what());
    }
  }
 public:
  Driver():Node("ranger_mini_sdk") {
    startup_=now().nanoseconds();
    load();
    tf_=std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    safety_=create_publisher<Safety>("/control/drive_safety",10);
    diagnostic_=create_publisher<Diag>("/diagnostics",10);
    odom_=create_publisher<Odom>("/odom",10);
    const auto qos=rclcpp::QoS(1).reliable().durability_volatile();
    origin_sub_=create_subscription<Reference>("/control/rm3_command_origin",qos,
      [this](Reference::ConstSharedPtr m) {
        origin_={stamp(m->header.stamp),stamp(m->time_ref),mono(),m->source};
        if(m->header.frame_id!="base_link" || origin_.stamp<=startup_) origin_={};
      });
    status_=create_subscription<Status>("/control/arbiter_status",qos,[this](Status::ConstSharedPtr m) {
      soft_locked_=m->state==Status::LOCKED && m->source==0 && m->app_soft_estop_active &&
        m->estop_active && m->estop_latched && m->health_fresh;
      grant_={stamp(m->stamp),mono(),m->lease_epoch,uint32_t(m->source),m->state==Status::DRIVING,
        m->drive_healthy,m->health_fresh,m->estop_active,m->estop_latched,bridge::mode_request(*m)};
      if (tx_ && grant_.stamp>0 && grant_.stamp<=startup_) {
        inhibit();  // Pre-restart data must not authorize a new process.
        return;
      }
      if(!grant_.valid() && tx_) {
        if(grant_.estop || grant_.latched || !grant_.healthy || !grant_.fresh) inhibit(false);
        else ctl_->revoke(0);
        cmd_={};
      }
    });
    command_=create_subscription<Velocity>("/control/cmd_vel",qos,[this](Velocity::ConstSharedPtr m) {
      const auto &v=m->twist;
      cmd_={stamp(m->header.stamp),mono(),m->header.frame_id=="base_link" &&
        v.linear.z==0 && v.angular.x==0 && v.angular.y==0,v.linear.x,v.linear.y,v.angular.z};
    });
    if(tx_) acquire_=create_service<Trigger>("~/request_can",
      [this](Trigger::Request::SharedPtr,Trigger::Response::SharedPtr r) {
        Time t=mono();
        if(control_feedback_ready(t) && !broken_ && !slip_ && !get_parameter("use_sim_time").as_bool() && state_.control==0 && state_.usable(t) && state_.sound(t) &&
            state_.still(t,cfg_) && !state_.changing && !grant_.latched && !grant_.estop) {
          try {bus_.send(request_can(cfg_));++sent_;r->success=true;}
          catch (...) {broken_=true;inhibit();}
        }
        r->message=r->success?"Requested once. Await actual feedback and fresh grant.":"Control request denied";
      });
    timer_=create_wall_timer(2ms,[this]{poll();});
  }
  ~Driver() override {halt();}
};
}
int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  try {rclcpp::spin(std::make_shared<rm3::Driver>());}
  catch(const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("ranger_mini_sdk"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();
}
