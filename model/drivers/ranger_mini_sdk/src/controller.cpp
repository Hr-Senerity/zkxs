#include "ranger_mini_sdk/core.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rm3 {
bool Origin::matches(const Grant &g) const {
  return pair==g.stamp && stamp>0 && stamp<=pair && g.source>=1 && g.source<=3 &&
    source=="zkxs_velocity_arbiter/"+std::to_string(g.epoch)+"/"+std::to_string(g.source);
}
bool Grant::valid() const {
  return driving && source!=0 && healthy && fresh && !estop && !latched;
}
Controller::Controller(Config cfg):cfg_(cfg) {
  if (!cfg.valid()) throw std::invalid_argument("unsafe RM3 configuration");
}
std::optional<Target> Controller::filter(const Command &c) {
  auto enabled=[](bool was,double value,double low,double high) {
    return was ? std::abs(value)>low : std::abs(value)>=high;
  };
  linear_active_=enabled(linear_active_,c.x,cfg_.linear_off,cfg_.linear_on);
  yaw_active_=enabled(yaw_active_,c.w,cfg_.yaw_off,cfg_.yaw_on);
  // An ambiguous small translation must not turn a curved path into a spin.
  if (!linear_active_ && std::abs(c.x)>cfg_.linear_off) return Target{};
  return limit(linear_active_?c.x:0,yaw_active_?c.w:0,cfg_);
}
void Controller::finish_switch(Time now,const char *result,bool confirmed,bool timeout_hit) {
  if (!switching_) return;
  auto &log=switch_log_;
  log.elapsed=std::max<Time>(0,now-switching_);
  log.result=result;
  if (confirmed) ++log.confirmed;
  else if (timeout_hit) ++log.timeouts;
  else ++log.aborted;
  switching_=settle_=0;
  pending_=Mode::unknown;
}
void Controller::revoke(uint64_t epoch,const char *reason,Time now) {
  finish_switch(now?now:last_tick_,reason);
  prepared_epoch_=0; requested_=Mode::unknown; moved_=false;
  preparation_start_=aligned_since_=ready_after_=0;
  linear_active_=yaw_active_=false;
  candidate_=Mode::unknown;candidate_at_=0;
  floor_=std::max({floor_,epoch,active_});
  active_=0; owner_=0; allowed_=false; previous_nav_vx_=0;
  accepted_origin_=origin_start_=0;
  stopped_=settle_=switching_=steering_at_=0;
  pending_=Mode::unknown;
  last_inner_=0;
}
void Controller::reset_fault() {
  revoke(active_);failed_=wheel_abort_=false;quiet_from_=quiet_sample_=0;
}
// A wheel event still aborts immediately. Only reclassify that local inhibit
// after a separate latched software stop and a full second of new zero reports.
// This never clears the arbiter latch, board faults, or a switch timeout.
bool Controller::settle_abort(const State &s,Time t,bool locked,uint64_t epoch) {
  if (!failed_ || !wheel_abort_ || !locked || !s.usable(t) || !s.sound(t) ||
      s.control!=1 || !aligned(s,switch_log_.target) || s.body_speed!=0 || s.spin!=0 ||
      s.speed!=Four{}) {
    quiet_from_=quiet_sample_=0;
    return false;
  }
  const Time sample=s.oldest_required();
  if (!quiet_from_ || sample<quiet_sample_ || sample-quiet_sample_>=motion_budget)
    quiet_from_=sample;
  quiet_sample_=sample;
  if (sample-quiet_from_<1000*ms) return false;
  revoke(epoch);
  reset_fault();
  ++switch_log_.settled_aborts;
  return true;
}
bool Controller::aligned(const State &s, Mode mode) const {
  if (s.mode!=mode || s.changing || (mode!=Mode::pivot && mode!=Mode::steer)) return false;
  const double turn=std::atan2(cfg_.front,cfg_.track/2);
  const double u=std::tan(std::abs(last_inner_));
  const double k=std::copysign(u/(cfg_.front+cfg_.track*.5*u),last_inner_);
  for(int i=0;i<4;++i) {
    const double lateral=(i%2==0?1:-1)*cfg_.track/2;
    const double expected=mode==Mode::pivot ? ((i==0||i==3)?-turn:turn) :
      std::atan2((i<2?cfg_.front:-cfg_.rear)*k,1-lateral*k);
    if (!(std::abs(s.angle[i]-expected)<=cfg_.tolerance)) return false;
  }
  return true;
}
bool Controller::steering_matches(const State &s,double inner,double tolerance) const {
  const double u=std::tan(std::abs(inner));
  const double k=std::copysign(u/(cfg_.front+cfg_.track*.5*u),inner);
  for (int i=0;i<4;++i) {
    const double lateral=(i%2 ? -1. : 1.)*cfg_.track/2;
    const double expected=std::atan2((i<2?cfg_.front:-cfg_.rear)*k,1-lateral*k);
    if (!(std::abs(s.angle[i]-expected)<=tolerance)) return false;
  }
  return true;
}
void Controller::observe(const State &s, Time t) {
  if (!s.sound(t) || s.control!=1 || (s.changing && pending_==Mode::unknown)) {
    revoke(active_,s.estop()?"estop":(!s.fresh(t)?"feedback expired":
      (s.control!=1?"lost control":"board fault or unexpected change")),t);
  }
  if (wheel_abort_ && (!s.usable(t) || !s.sound(t) || s.control!=1 ||
      !aligned(s,switch_log_.target) || s.speed!=Four{} || s.body_speed!=0 || s.spin!=0))
    quiet_from_=quiet_sample_=0;
  if (!s.still(t,cfg_)) {
    stopped_=settle_=0;
    // Observe every sample, including a transient between two command ticks.
    if (pending_!=Mode::unknown && !s.wheels_within(t,cfg_.switch_wheel_tolerance)) {
      switch_log_.abort_speed=s.speed;
      wheel_abort_=true;
      failed_=true;
      revoke(active_,"wheel moved during switch",t);
    }
  }
  if (requested_!=Mode::unknown && (!s.still(t,cfg_) || !aligned(s,requested_))) {
    aligned_since_=0;
    if (pending_!=Mode::unknown) settle_=0;
    if (prepared_epoch_ && (!moved_ || s.mode!=requested_ || requested_==Mode::pivot))
      revoke(active_,"teleop alignment lost",t);
  }
}
Action Controller::stop(const State &s, Time t, const char *why) {
  const bool need=driving_;
  previous_nav_vx_=0;
  driving_=false;
  sent_=stamp_=received_=0;
  return {need && s.control==1 && recent(t,s.sys_at,3000*ms) ? encode({}) : Frame{},why};
}
Action Controller::step(const State &s,const Command &c,const Grant &g,Time t,Time ros) {
  return evaluate(s,c,g,t,ros,nullptr);
}
Action Controller::step_guarded(const State &s,const Command &c,const Grant &g,const Origin &o,Time t,Time ros) {
  return evaluate(s,c,g,t,ros,&o);
}
Action Controller::evaluate(const State &s,const Command &c,const Grant &g,Time t,Time ros,const Origin *origin) {
  const bool gap=last_tick_ && (!recent(t,last_tick_) || ros<last_ros_ || ros-last_ros_>=timeout);
  last_tick_=t;last_ros_=ros;
  observe(s,t);
  if (switching_ && t-switching_>=3000*ms) {
    finish_switch(t,"timeout",false,true);
    failed_=true;
  }
  if (gap || failed_ || !s.sound(t) || (origin && !s.usable(t)) || s.control!=1 ||
      (s.changing && pending_==Mode::unknown) || ros<=0) {
    revoke(g.epoch,gap?"clock gap":"inhibited");
    return stop(s,t,failed_?"switch failure":"inhibited");
  }
  if (!allowed_) {
    allowed_=true; permit_=ros;
    return stop(s,t,"awaiting new pair");
  }
  if (s.still(t,cfg_)) {if (!stopped_) stopped_=t;}
  if (!g.valid() || !recent(t,g.received) || !recent(t,c.received) ||
      !recent(ros,g.stamp) || !recent(ros,c.stamp) || g.epoch<=floor_ ||
      g.stamp<=permit_ || c.stamp<=permit_ || !c.frame_ok || c.y!=0 ||
      !std::isfinite(c.x) || !std::isfinite(c.w)) {
    if (active_ || g.estop || g.latched)
      revoke(g.epoch,"invalid or expired grant");
    return stop(s,t,"unauthorized");
  }
  if (active_ && (g.epoch!=active_ || g.source!=owner_)) {
    revoke(active_);
    return stop(s,t,"new owner");
  }
  // A split arrival must not keep a previously transmitted sample alive past its deadline.
  if (origin && accepted_origin_ && (!recent(ros,accepted_origin_,motion_budget) ||
      !recent(t,origin_start_,motion_budget))) {
    revoke(g.epoch,"source expired",t);
    return stop(s,t,"source expired");
  }
  if (g.stamp!=c.stamp || (origin && origin->pair!=g.stamp)) {
    // Never extend motion while a new DDS pair is incomplete.
    if (driving_ && c.stamp>=stamp_ && g.stamp>=stamp_ &&
        recent(ros,stamp_) && recent(t,received_) && recent(t,sent_,20*ms))
      return {{},"pair pending"};
    candidate_=Mode::unknown;
    if (previous_nav_vx_>0) ++steering_stats_.unpaired_stops;
    return stop(s,t,"unpaired");
  }
  if (origin) {
    if (!origin->matches(g) || origin->stamp<=permit_ || origin->stamp<accepted_origin_ ||
        !recent(ros,origin->stamp,motion_budget) || !recent(t,origin->received,motion_budget)) {
      if(active_) revoke(g.epoch,"missing or stale origin",t);
      return stop(s,t,"invalid origin");
    }
    // Deduct time already spent upstream, including queueing to the first callback.
    const Time start=std::min(t-(ros-origin->stamp),origin->received-(g.stamp-origin->stamp));
    origin_start_ = origin->stamp==accepted_origin_ ? std::min(origin_start_,start) : start;
    accepted_origin_=origin->stamp;
    if (!recent(t,origin_start_,motion_budget)) {
      revoke(g.epoch,"source expired",t);
      return stop(s,t,"source expired");
    }
  }
  if (c.stamp<high_water_ || c.stamp<stamp_ || (stamp_ && (!recent(t,received_) && c.stamp==stamp_))) {
    revoke(g.epoch);return stop(s,t,"replay");
  }
  high_water_=c.stamp;
  active_=g.epoch;owner_=g.source;
  auto target=filter(c);
  if (!target) {revoke(g.epoch);return stop(s,t,"unreachable");}
  // Only the accepted, stamp-paired TELEOP sample can prepare the wheels.
  // Zero commands cannot move the chassis. No buffered twist survives readiness.
  if (origin && g.source==3) {
    const Mode want=g.requested==1?Mode::steer:g.requested==2?Mode::pivot:Mode::unknown;
    const bool zero=c.x==0 && c.w==0;
    auto reject=[&](const char *why){ revoke(g.epoch,why,t); return stop(s,t,why); };
    if (want==Mode::unknown || (requested_!=Mode::unknown && requested_!=want))
      return reject("invalid teleop mode");
    if (!preparation_start_) {preparation_start_=t;requested_=want;}
    if (!prepared_epoch_ && t-preparation_start_>=3000*ms) {
      failed_=true;return reject("teleop preparation timeout");
    }
    if (zero) {
      if (moved_) return reject("teleop released");
      if (pending_==Mode::unknown && !s.still(t,cfg_)) return reject("not stationary");
      if (pending_==Mode::unknown && s.mode==want) {
        if (!aligned(s,want) || s.angles_at<=preparation_start_ ||
            s.wheels_at<=preparation_start_ || s.mode_at<=preparation_start_) aligned_since_=0;
        else if (!aligned_since_) aligned_since_=t;
        else if (!prepared_epoch_ && t-aligned_since_>=100*ms) {
          prepared_epoch_=g.epoch; ready_after_=ros;
        }
        return stop(s,t,"teleop preparation");
      }
      target->mode=want;
    } else {
      if (prepared_epoch_!=g.epoch || origin->stamp<=ready_after_ || target->mode!=want ||
          s.mode!=want || s.changing || (want==Mode::pivot && !aligned(s,want)))
        return reject("teleop not prepared");
      moved_=true;
    }
  }
  if (pending_!=Mode::unknown) {
    // A tolerated wheel transient may only extend the wait. Require the
    // normal standstill threshold for the entire mechanical dwell.
    bool ready=s.still(t,cfg_) && !s.changing && s.mode==pending_ && s.mode_at>switching_ &&
      s.angles_at>switching_ && s.wheels_at>switching_;
    const double turn=std::atan2(cfg_.front,cfg_.track/2);
    for (int i=0;i<4 && ready;++i) {
      const double expected=pending_==Mode::steer ? 0 : ((i==0||i==3)?-turn:turn);
      ready=std::abs(s.angle[i]-expected)<=cfg_.tolerance;
    }
    if (!ready) settle_=0;
    else if (!settle_) settle_=t;
    else if (t-settle_>=100*ms) {
      finish_switch(t,"confirmed",true);
      if (origin && g.source==3) {
        prepared_epoch_=g.epoch;ready_after_=ros;
        return stop(s,t,"teleop switch confirmed");
      }
      linear_active_=yaw_active_=false;
      permit_=ros; last_inner_=0;steering_at_=0;
      accepted_origin_=origin_start_=0;
      active_=0;owner_=0;settle_=0;
    }
    return stop(s,t,"switching");
  }
  if (target->mode!=candidate_) {
    candidate_=target->mode;
    candidate_at_=t;
  }
  if (target->mode==Mode::unknown) {
    last_inner_=0;steering_at_=0;
    return stop(s,t,"zero");
  }
  if (target->mode!=s.mode) {
    if (driving_) stopped_=0;
    if (driving_ || !stopped_ || t-stopped_<150*ms || t-candidate_at_<60*ms) return stop(s,t,"braking");
    pending_=target->mode; switching_=t;
    ++switch_log_.requests;
    switch_log_.target=pending_;
    switch_log_.started=t;
    switch_log_.result="waiting";
    switch_log_.elapsed=0;
    return {request_mode(pending_,cfg_),"mode request"};
  }
  if (s.mode==Mode::pivot) {
    const double a=std::atan2(cfg_.front,cfg_.track/2);
    for (int i=0;i<4;++i) if (std::abs(s.angle[i]-((i==0||i==3)?-a:a))>cfg_.tolerance)
      return stop(s,t,"unverified pivot angles");
  }
  if (sent_ && recent(t,sent_,20*ms)) return {{},"waiting"};
  if (s.mode==Mode::steer) {
    // Enforce the same angular slew, even during small tracking corrections.
    const double dt=steering_at_ ? std::min(.05,(t-steering_at_)*1e-9) : .02;
    double bound=cfg_.steer_rate*dt;
    const double next=std::clamp(target->inner,last_inner_-bound,last_inner_+bound);
    double peak=0;
    for (auto a:s.angle) peak=std::max(peak,std::abs(a));
    const bool nav=origin && g.source==1;
    const bool slewing=next!=target->inner;
    const bool aligned_step=std::abs(peak-std::abs(next))<=cfg_.tolerance &&
      steering_matches(s,next,cfg_.tolerance);
    if (nav) ++steering_stats_.requests;
    if (!aligned_step) {
      if (nav) ++steering_stats_.alignment_zero;
      target->vx=0;
    } else if (slewing) {
      // Continue only an existing, measured forward movement. Require fresh
      // wheel feedback aligned with BOTH the next setpoint and the final arc.
      // The 1 mrad margin covers the steering command wire quantization.
      const double gap=std::min(cfg_.tolerance,.060)-.001;
      const bool track=cfg_.nav_track_small_corrections && nav &&
        driving_ && recent(t,sent_,40*ms) && previous_nav_vx_>cfg_.stop &&
        previous_nav_vx_<=.10 && target->vx>cfg_.stop && target->vx<=.10 &&
        s.body_speed>cfg_.stop && s.body_speed<=.10 &&
        !s.changing && s.usable(t) &&
        std::all_of(s.speed.begin(),s.speed.end(),[&](double v){return v>cfg_.stop && v<=cfg_.wheel_limit();}) &&
        std::abs(target->inner-last_inner_)<=gap &&
        steering_matches(s,next,gap) && steering_matches(s,target->inner,gap);
      if (track) {
        // Never accelerate during a correction. Respect the speed and yaw
        // limits for the intermediate curvature, not just the requested one.
        const double u=std::tan(next);
        const double k=u/(cfg_.front+cfg_.track*.5*std::abs(u));
        const double vx=std::min(previous_nav_vx_,target->vx);
        const auto cap=limit(vx,k*vx,cfg_);
        target->vx=cap ? cap->vx : 0.;
        if(target->vx>0) ++steering_stats_.tracked;
        else ++steering_stats_.slew_zero;
      } else {
        if (nav) ++steering_stats_.slew_zero;
        target->vx=0;
      }
    }
    if (peak>.349) target->vx=std::clamp(target->vx,-.7,.7);
    last_inner_=target->inner=next;steering_at_=t;
  }
  if (stamp_!=c.stamp) {received_=std::min(c.received,g.received);stamp_=c.stamp;}
  driving_=true;sent_=t;
  const auto frame=encode(*target);
  previous_nav_vx_=(origin && g.source==1 && s.mode==Mode::steer && target->vx>0)
    ? (frame.data[0]*256+frame.data[1])/1000. : 0.;
  return {frame,"command"};
}
}  // namespace rm3
