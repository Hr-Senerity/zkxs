#include "ranger_mini_sdk/core.hpp"
#include <algorithm>
#include <cmath>
#include <numbers>
#ifdef RM3_PROJECT_ODOM
#include "odom_all_model/odometry.hpp"
#endif

namespace rm3 {
bool Config::valid() const {
  for (double d : {front,rear,track,radius,forward,reverse,yaw,rpm,stop,residual,
                   max_angle,min_radius,steer_rate,tolerance,wheel_limit()}) {
    if (!std::isfinite(d) || d<=0) return false;
  }
  for (auto map : {angle_map,speed_map}) {
    unsigned mask=0;
    for (int i : map) {
      if (i==0 || i < -4 || i>4) return false;
      mask |= 1u << std::abs(i);
    }
    if (mask!=30) return false;
  }
  for (auto v : angle_zero) if (!(std::abs(v)<.5)) return false;
  // Legacy profiles inherit the stop threshold. Reject any larger override
  // beyond the configured switch limit (including rad/s unit errors).
  if (!(switch_wheel_tolerance>=stop &&
        (switch_wheel_tolerance==stop || switch_wheel_tolerance<=.030))) return false;
  // Dual Ackermann conversion below assumes the midpoint origin.
  if (!(linear_off>=0 && linear_off<linear_on && linear_on<=std::min(forward,reverse) &&
        yaw_off>=0 && yaw_off<yaw_on && yaw_on<=yaw)) return false;
  return std::abs(front-rear)<1e-6 && front<=1 && track<=2 && radius<=.5 &&
    min_radius>track/2 && max_angle<=.698 && forward<=2 && reverse<=2 && yaw<=3.259 &&
    deadband>=0 && deadband<=stop && stop<=.05 && tolerance<.3 && (dlc==1 || dlc==8);
}
double Config::wheel_limit() const {return radius*rpm*(2*std::numbers::pi/60);}
std::optional<Target> limit(double v, double w, const Config &c) {
  if (!c.valid() || !std::isfinite(v) || !std::isfinite(w)) return {};
  if (v==0 && w==0) return Target{};
  const double b=c.track/2, a=c.front;
  if (v==0) {
    const double cap=std::min(c.yaw,c.wheel_limit()/std::hypot(a,b));
    return Target{Mode::pivot,0,std::clamp(w,-cap,cap),0};
  }
  // tan(|inner|) = a / (R - b). Bound the requested arc before applying
  // speed limits. Reverse travel changes the steering sign, not the yaw sign.
  const double max_k=1/std::max(c.min_radius,b+a/std::tan(c.max_angle));
  const double requested=w/v;
  const double k=std::clamp(requested,-max_k,max_k);
  const double inner=std::clamp(std::atan2(a*k,1-b*std::abs(k)),-c.max_angle,c.max_angle);
  // The outer wheel traces the longest arc. Clip v at fixed curvature.
  const double ratio=std::hypot(1+b*std::abs(k),a*k);
  double cap=std::min(v>0?c.forward:c.reverse,c.wheel_limit()/ratio);
  if (std::abs(inner)>.349) cap=std::min(cap,.70); // match the CAN encoder
  if (k!=0) cap=std::min(cap,c.yaw/std::abs(k));
  const auto vx=std::clamp(v,-cap,cap);
  return Target{Mode::steer,vx,k*vx,inner,k!=requested};
}
std::optional<Twist> forward(const State &s, const Config &c) {
  // Least squares over all four vector observations. Center positions first.
  const double offset=(c.front-c.rear)/2, a=(c.front+c.rear)/2;
  double xx=0, xy=0, rot=0, norm=0;
  Four vx{},vy{},x{a,a,-a,-a},y{c.track/2,-c.track/2,c.track/2,-c.track/2};
  for (int i=0;i<4;++i) {
    const double u=std::abs(s.speed[i])<=c.deadband ? 0 : s.speed[i];
    vx[i]=u*std::cos(s.angle[i]);
    vy[i]=u*std::sin(s.angle[i]);
    xx+=vx[i]; xy+=vy[i];
    rot+=x[i]*vy[i]-y[i]*vx[i];
    norm+=x[i]*x[i]+y[i]*y[i];
  }
  Twist out{xx/4,xy/4,rot/norm};
  for (int i=0;i<4;++i) {
    const double r=std::hypot(vx[i]-out.vx+out.wz*y[i],vy[i]-out.vy-out.wz*x[i]);
    if (!std::isfinite(r) || r>c.residual) return {};
  }
  out.vy-=out.wz*offset;
  return out;
}
std::optional<Comparison> compare_feedback(const State &s,const Twist &v,Time t) {
  if (!s.sound(t) || s.changing) return {};
  const auto stamps={s.motion_at,s.wheels_at,s.angles_at,s.mode_at};
  const auto [lo,hi]=std::minmax_element(stamps.begin(),stamps.end());
  const Time skew=*hi-*lo;
  if (skew>30*ms) return {};
  // 0x221 angular field is spin velocity, not Ackermann yaw rate.
  const double d=s.mode==Mode::steer ? s.body_speed-v.vx : s.spin-v.wz;
  if (!std::isfinite(d)) return {};
  return Comparison{s.mode,d,skew};
}
Pose integrate(Pose p, Twist v, double dt) {
  if (!(dt>0 && dt<.1)) return p;
#ifdef RM3_PROJECT_ODOM
  odom_all_model::Pose2D pose{};
  pose.x=p.x; pose.y=p.y; pose.yaw=p.yaw;
  odom_all_model::Twist2D twist{};
  twist.vx=v.vx; twist.vy=v.vy; twist.wz=v.wz;
  auto next=odom_all_model::integrate_odometry(pose,twist,dt);
  return {next.x,next.y,next.yaw};
#else
  const double h=v.wz*dt/2, u=p.yaw+h;
  const double mul=dt*(std::abs(h)<1e-9?1:std::sin(h)/h);
  return {p.x+mul*(std::cos(u)*v.vx-std::sin(u)*v.vy),
          p.y+mul*(std::sin(u)*v.vx+std::cos(u)*v.vy),
          std::remainder(p.yaw+2*h,2*std::numbers::pi)};
#endif
}
}  // namespace rm3
