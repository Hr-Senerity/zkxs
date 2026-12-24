#include "ranger_mini_sdk/core.hpp"
#include "ranger_mini_sdk/battery.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace rm3;
#define CHECK(x) do {if (!(x)) throw std::runtime_error(std::to_string(__LINE__) + " " #x);} while (0)
bool close(double a,double b){return std::abs(a-b)<1e-8;}
bool zero(Frame f){return f.id==0x111 && f.data==Frame{}.data;}
const Time begin_at=5000*ms;

void protocol() {
  const Time t=begin_at;
  State s;Config c;
  Frame f{0x211,8,{0,1,1,0,0,0,0,128}};
  CHECK(s.receive(f,t,c) && s.estop() && s.mv==25600);
  for (unsigned bit=0;bit<32;++bit) {
    f.data={};f.data[7-bit/8]=1u<<(bit%8);
    CHECK(s.receive(f,t,c) && s.faults==(1u<<bit) && s.estop()==(bit==7));
    CHECK(s.chassis_fault()==(bit!=7));
    f.data[7]|=0x80;
    CHECK(s.receive(f,t,c) && s.estop() && s.chassis_fault()==(bit!=7));
  }
  f.dlc=7;CHECK(!s.receive(f,t+ms,c) && s.sys_at==t);
  CHECK(!s.receive({0x991,8,{}},t,c));
  CHECK(s.receive({0x361,8,{80,90,10,0}},t,c) && s.soc==80 && s.bms_mv==25600);
  // Captured RM3 BMS sample 5B641356FFFB00DE, plus signed and invalid cases.
  CHECK(s.receive({0x361,8,{91,100,0x13,0x56,0xff,0xfb,0,0xde}},t,c));
  CHECK(s.soc==91 && s.soh==100 && s.bms_mv==49500);
  CHECK(s.bms_current_ma==-500 && s.bms_temperature_deci_c==222);
  CHECK(s.receive({0x361,8,{101,255,0,0,0,6,0xff,0xf6}},t,c));
  CHECK(s.soc==-1 && s.soh==-1 && !s.bms_mv);
  CHECK(s.bms_current_ma==600 && s.bms_temperature_deci_c==-10);
  CHECK(!s.receive({0x361,7,{}},t+ms,c) && s.battery_at==t);
  CHECK(s.receive({0x291,3,{2,0,1}},t,c) && s.drive_mode==1 && s.mode==Mode::pivot);
  CHECK(!s.receive({0x291,3,{0,0,2}},t+ms,c) && s.mode_at==t && s.drive_mode==1);
  CHECK(s.receive({0x291,3,{0,1,0}},t,c) && s.drive_mode==0 && s.changing);
  CHECK(s.receive({0x271,8,{0,100,255,156,0,50,255,206}},t,c));
  CHECK((s.angle==Four{-.05,.1,.05,-.1}));
  f={0x281,8,{3,232,252,24,1,244,254,12}};
  CHECK(s.receive(f,t,c) && (s.speed==Four{-.5,1,.5,-1}));
  c.angle_map={-4,1,-3,2}; c.angle_zero={.01,0,.02,0};
  CHECK(s.receive({0x271,8,{0,100,255,156,0,50,255,206}},t,c));
  CHECK(close(s.angle[0],.04) && close(s.angle[2],-.07));
  c.speed_map={-3,2,-1,4};CHECK(s.receive(f,t,c) && s.speed[0]==-.5);
  CHECK(!s.receive({0x291,3,{4}},t,c));
  CHECK(!s.receive({0x291,8,{0}},t,c));
  CHECK(request_mode(Mode::crab,c).id==0 && request_mode(Mode::park,c).id==0);
  CHECK(request_mode(Mode::pivot,c).data[0]==2 && request_can(c).id==0x421);
  CHECK(recent(t+2999*ms,t,3000*ms) && !recent(t+3000*ms,t,3000*ms));
  BatteryEstimate bat({20000,24000,26000},{0,60,100});
  bat.observe(25000,true);CHECK(bat.take_percent()==80);
  bat.observe(23500,true);bat.observe(0,false);CHECK(!bat.take_percent());
  CHECK(!BatteryEstimate({1,1},{0,100}).configured());
  State bms{};
  CHECK(!bms_percent(bms,t,true));
  for (int value=0;value<=255;++value) {
    CHECK(bms.receive({0x361,8,{static_cast<uint8_t>(value),100,0x13,0x56}},t,c));
    const auto expected=value<=100?std::optional<int>(value):std::nullopt;
    CHECK(bms_percent(bms,t,true)==expected);
    CHECK(bms_percent(bms,t+bms_timeout-1,true)==expected);
    CHECK(!bms_percent(bms,t+bms_timeout,true));
    CHECK(!bms_percent(bms,t-1,true));
    CHECK(!bms_percent(bms,t,false));
  }
  CHECK(bms.receive({0x361,8,{0,100,0x13,0x56}},t+ms,c));
  CHECK(bms_percent(bms,t+ms,true)==0);
  std::cout<<"PASS P08: 256 SOC bytes, expiry, invalid status, recovery at 0%\n";
  std::cout<<"PASS protocol: faults, DLC, drive mode, FR/RR/RL/FL, signed BMS current and temperature\n";
}
void geometry() {
  Config c;
  CHECK(c.valid());
  Config bad=c;bad.speed_map[2]=2;CHECK(!bad.valid());
  bad=c;bad.yaw=NAN;CHECK(!bad.valid());
  CHECK(!limit(NAN,0,c) && !limit(1,INFINITY,c) && !limit(.1,.8,bad));
  CHECK(close(limit(.05,.12,c)->wz,.10));
  CHECK(close(limit(-.03,.10,c)->wz,.06));
  CHECK(!limit(.05,.10,c)->curvature_limited);
  Config narrow=c;narrow.max_angle=.30;
  auto angle=limit(-.1,.8,narrow);
  CHECK(angle && angle->curvature_limited && close(angle->inner,-.30));
  CHECK(close(angle->wz,.1/(narrow.track/2+narrow.front/std::tan(.30))));
  int count=0;
  for(int i=-100;i<=100;++i) for(int j=-100;j<=100;++j) {
    auto a=limit(i*.012,j*.01,c);
    CHECK(a);
    ++count;
    CHECK(std::abs(a->wz)<=c.yaw+1e-9);
    CHECK(a->vx>=-c.reverse && a->vx<=c.forward);
    CHECK(std::abs(a->inner)<=c.max_angle);
    if (i!=0) {
      const double requested=j*.01/(i*.012);
      CHECK(a->mode==Mode::steer && a->vx*i>0);
      CHECK(close(a->wz/a->vx,std::copysign(std::min(std::abs(requested),2.),requested)));
      CHECK(a->curvature_limited==(std::abs(requested)>2.));
      CHECK(std::abs(a->wz)<=std::abs(j*.01)+1e-9);
    } else CHECK(a->mode==(j==0?Mode::unknown:Mode::pivot));
    State state;
    auto frame=encode(*a); CHECK(state.receive({0x221,8,frame.data},begin_at,c));
    CHECK(std::abs(state.steer)<=c.max_angle && std::abs(state.spin)<=c.yaw);
    for(int n=0;n<4;n++) {
      const double x=n<2?c.front:-c.rear,y=(n%2?-1.:1.)*c.track/2;
      const double u=a->vx-y*a->wz,v=x*a->wz;
      const double vel=std::copysign(std::hypot(u,v),u);
      CHECK(std::abs(vel)<=c.wheel_limit()+1e-9);
      state.speed[n]=vel;
      state.angle[n]=u==0?0:std::atan(v/u);
    }
    c.deadband=0;
    auto r=forward(state,c);
    CHECK(r && close(r->vx,a->vx) && close(r->wz,a->wz) && close(r->vy,0));
  }
  c.forward=2;c.rpm=500;c.yaw=3.;
  CHECK(limit(1.5,2.1,c)->vx<=.70);
  State wrong;wrong.speed[0]=1;CHECK(!forward(wrong,c));
  Pose p;for(int i=0;i<50;++i) p=integrate(p,{1,0,1},.02);
  CHECK(close(p.x,std::sin(1.)) && close(p.y,1-std::cos(1.)));
  CHECK(integrate({}, {1,0,0},.1).x==0);
  std::cout<<"PASS kinematics: "<<count<<" requests, bounded arcs, residual, gaps\n";
}
struct Rig {
  Config config;Controller driver{config};State board;
  Time now=begin_at;
  Command req{};Grant grant{};
  void refresh() {
    board.sys_at=board.angles_at=board.wheels_at=board.motion_at=board.mode_at=now;
  }
  explicit Rig(Config c=Config{}):config(c) {
    board.system=0;board.control=1;board.changing=false;board.mode=Mode::steer;
    refresh();driver.step(board,req,grant,now,now);
  }
  void tick(int delta=20,double v=.2,double w=0,uint64_t epoch=1) {
    now+=delta*ms;refresh();
    req={now,now,true,v,0,w};
    grant={now,now,epoch,1,true,true,true,false,false};
  }
  Frame run(){return driver.step(board,req,grant,now,now).frame;}
  void drive(){tick();auto f=run();CHECK(f.id==0x111 && f.data[1]==200);}
};
void safety() {
  for(int i=0;i<17;i++) {
    Rig r;r.drive();r.tick();
    switch(i) {
      case 0:r.req.y=.1;break;
      case 1:r.req.x=NAN;break;
      case 2:r.grant.epoch=0;break;
      case 3:r.grant.source=0;break;
      case 4:r.grant.estop=true;break;
      case 5:r.grant.latched=true;break;
      case 6:r.grant.healthy=false;break;
      case 7:r.grant.fresh=false;break;
      case 8:r.req.frame_ok=false;break;
      case 9:r.req.stamp+=ms;break;
      case 10:r.grant.stamp-=ms;break;
      case 11:r.board.faults=0x80;break;
      case 12:r.board.wheels_at-=timeout;break;
      case 13:r.board.angles_at-=timeout;break;
      case 14:r.board.mode_at-=timeout;break;
      case 15:r.board.sys_at-=timeout;break;
      case 16:r.grant.driving=false;break;
    }
    CHECK(zero(r.run()));
  }
  for(auto age:{84,85,99,100,101}) {
    Rig r;r.tick(60);r.grant.driving=false;r.run();r.tick(60);
    r.grant.stamp=r.req.stamp=r.now-age*ms;
    CHECK((r.run().id!=0)==(age<85));
    r.board.wheels_at=r.now-age*ms;
    CHECK(r.board.still(r.now,r.config)==(age<100));
  }
  Rig r;r.drive();
  r.board.faults=0x80;r.driver.observe(r.board,r.now);r.board.faults=0;
  CHECK(zero(r.run()));r.tick();CHECK(!r.run().id);
  r.tick(20,.2,0,2);CHECK(r.run().data[1]==200);
  r.tick();r.board.control=3;CHECK(!r.run().id);
  Rig order;order.drive();order.tick(20,0);CHECK(zero(order.run()));
  order.tick();order.req.stamp=order.grant.stamp=order.now-30*ms;
  CHECK(order.run().id==0); // do not replay a motion older than a stop
  Rig pulse;pulse.drive();pulse.tick(20,0,.3);
  CHECK(zero(pulse.run()));
  for(int k=0;k<7;++k){pulse.tick(20,0,.3);CHECK(!pulse.run().id);}
  Rig p;p.board.speed[2]=.01;
  for(int i=0;i<12;++i) {p.tick(20,0,.2);CHECK(!p.run().id);}
  p.board.speed={};
  Frame action;
  for(int i=0;i<9;++i) {p.tick(20,0,.2);action=p.run();}
  CHECK(action.id==0x141 && action.data[0]==2);
  p.board.mode=Mode::pivot;
  double a=std::atan2(.247,.185);
  p.board.angle={-a,a,a,-a};
  for(int i=0;i<6;++i) {p.tick(20,0,.2);CHECK(!p.run().id);}
  const auto &result=p.driver.switch_log();
  CHECK(result.requests==1 && result.confirmed==1 && result.elapsed==120*ms);
  CHECK(p.run().id==0); // same command must not resume motion after switching
  for (int i=0;i<11;++i) {p.tick(20,0,.2);CHECK(!p.run().id);}
  p.tick(20,0,.2);CHECK(p.run().data[3]==200);
  Rig q;
  for(int i=0;i<165;++i) {q.tick(20,0,-.2);CHECK(q.run().id!=0x111);}
  CHECK(q.driver.blocked());
  CHECK(q.driver.switch_log().timeouts==1 && q.driver.switch_log().elapsed==3000*ms);
  std::cout<<"PASS safety: 17 rejects, 99/100/101 ms, transient stop, epoch, takeover, mode handshake and timeout\n";
}
void feedback() {
  Rig r;r.tick();
  auto &b=r.board;
  b.body_speed=.17;b.spin=1.;
  auto a=compare_feedback(b,{.2,0,.4},r.now);
  CHECK(a && close(a->difference,-.03) && a->mode==Mode::steer);
  b.mode=Mode::pivot;b.motion_at-=30*ms;
  a=compare_feedback(b,{0,0,.75},r.now);
  CHECK(a && close(a->difference,.25) && a->skew==30*ms);
  b.motion_at--;CHECK(!compare_feedback(b,{},r.now));
  r.refresh();b.changing=true;CHECK(!compare_feedback(b,{},r.now));
  b.changing=false;b.faults=128;CHECK(!compare_feedback(b,{},r.now));
  b.faults=0;CHECK(!compare_feedback(b,{},r.now+timeout));
  for (unsigned id:{0x211,0x221,0x271,0x281,0x291,0x361}) {
    for(int len=0;len<=9;len++) {
      State invalid;
      const auto expected=id==0x291?3:8;
      CHECK(invalid.receive({id,uint8_t(len),{}},r.now,r.config)==(len==expected));
    }
  }
  State invalid;
  CHECK(!invalid.receive({0x281,8,{127,255}},r.now,r.config) && !invalid.wheels_at);
  CHECK(!invalid.receive({0x271,8,{127,255}},r.now,r.config) && !invalid.angles_at);
  CHECK(!invalid.receive({0x291,3,{0,3}},r.now,r.config));
  std::cout<<"PASS feedback: mode-specific signed residuals, 30 ms skew, bad frames and expiry\n";
}
void navigation() {
  Config c;c.linear_on=c.linear_off;CHECK(!c.valid());
  c=Config{};c.yaw_off=NAN;CHECK(!c.valid());
  Rig r;
  for(int i=0;i<25;++i) {
    r.tick(20,i%2?.003:-.001,i%2?.012:-.014);
    CHECK(!r.run().id);
  }
  r.tick(20,.006);CHECK(r.run().data[1]==6);
  r.tick(20,.003);CHECK(r.run().data[1]==3);
  r.tick(20,.002);CHECK(zero(r.run()));
  r.tick(20,.003);CHECK(!r.run().id);
  for(int i=0;i<20;++i) {
    r.tick(20,0,i%2?.016:0);
    CHECK(!r.run().id);
  }
  CHECK(!r.driver.switch_log().requests);
  for(int i=0;i<4;++i){r.tick(20,0,i==0?.020:.009);r.run();}
  CHECK(r.driver.switch_log().requests==1);
  r.tick(20,0,.02);r.board.speed[1]=.03;r.run();
  CHECK(r.driver.blocked() && r.driver.switch_log().aborted==1);
  CHECK(r.driver.switch_log().abort_speed[1]==.03);
  r.board.mode=Mode::pivot;
  double theta=std::atan2(.247,.185);
  r.board.angle={-theta,theta,theta,-theta};
  r.board.speed={};
  for (int i=0;i<60;i++) {r.tick(20);CHECK(!r.driver.settle_abort(r.board,r.now,false,10));}
  for (int i=0;i<48;i++) {r.tick(20);CHECK(!r.driver.settle_abort(r.board,r.now,true,10));}
  r.board.faults=4;CHECK(!r.driver.settle_abort(r.board,r.now,true,10));r.board.faults=0;
  r.board.speed[0]=.001; CHECK(!r.driver.settle_abort(r.board,r.now,true,10));r.board.speed={};
  for(int i=0;i<50;i++) {r.tick(20);CHECK(!r.driver.settle_abort(r.board,r.now,true,10));}
  r.tick(20);CHECK(r.driver.settle_abort(r.board,r.now,true,10));
  CHECK(!r.driver.blocked() && r.driver.switch_log().settled_aborts==1);
  for(int i=0;i<20;i++) {r.tick(20,0,.1);CHECK(!r.run().id);}
  std::cout<<"PASS wheel abort: latched stop, post-zero dwell, no old grant replay\n";
  Rig arc;
  int moving=0;
  double last=0;
  // Synthetic wheel alignment follows the previous command by one frame.
  for (int i=0;i<400;i++) {
    double w=.12*std::sin(i*.02);
    arc.tick(20,.20,w);
    Frame a=arc.run();CHECK(a.id==0x111);
    State wire;CHECK(wire.receive({0x221,8,a.data},arc.now,c));
    CHECK(std::abs(wire.steer-last)<=arc.config.steer_rate*.02+.00101);
    last=wire.steer;
    const double k=std::tan(last)/(.247+.185*std::abs(std::tan(last)));
    for(int j=0;j<4;++j)
      arc.board.angle[j]=std::atan2((j<2?.247:-.247)*k,1-(j%2?-.185:.185)*k);
    if(wire.body_speed>0) ++moving;
  }
  CHECK(moving>390 && !arc.driver.switch_log().requests);
  Rig reverse;reverse.tick(20,-.04);auto out=reverse.run();
  CHECK(out.id==0x111 && out.data[0]==255 && out.data[1]==216);
  reverse.tick(20,0);CHECK(zero(reverse.run()));
  Rig tight;tight.drive();tight.tick(20,.01,.2);
  auto ramp=tight.run();
  CHECK(ramp.id==0x111 && !ramp.data[0] && !ramp.data[1] && ramp.data[7]>0);
  tight.drive();
  Rig lag;lag.drive();lag.tick(100);CHECK(zero(lag.run()));
  Rig jump;jump.drive();jump.tick();CHECK(zero(jump.driver.step(jump.board,jump.req,jump.grant,jump.now,begin_at).frame));
  std::cout<<"PASS navigation: near-zero hysteresis, mode abort, "<<moving
           <<"/400 S-curve moving frames, reverse, tight turn, scheduler and clock gaps\n";
}

void bounded_arcs() {
  for(int source:{1,2,3}) for(double v:{.05,-.03}) for(double w:{.12,-.12}) {
    Rig r;
    auto issue=[&](double x,double yaw) {
      r.tick(20,x,yaw);
      r.grant.source=source;
      if(source==3) r.grant.requested=1;
      const auto f=r.run();
      CHECK(!f.id || f.id==0x111);
      State wire;
      CHECK(wire.receive({0x221,8,f.data},r.now,r.config));
      CHECK(wire.spin==0);
      // Delayed by one period, using only the angle on the actual CAN frame.
      const double u=std::tan(wire.steer);
      const double k=u/(r.config.front+r.config.track/2*std::abs(u));
      CHECK(std::abs(k)<=1/r.config.min_radius+1e-9);
      for (int i=0;i<4;++i)
        r.board.angle[i]=std::atan2((i<2?r.config.front:-r.config.rear)*k,
                                    1-(i%2?-1:1)*r.config.track/2*k);
      return wire;
    };
    for(int i=0;i<35;++i) issue(.1,0);
    CHECK(close(issue(.1,0).body_speed,.1));
    CHECK(issue(v,w).body_speed==0);
    for(int i=0;i<65;++i) issue(v,w);
    auto wire=issue(v,w);
    CHECK(close(wire.body_speed,v) && wire.steer*v*w>0);
    CHECK(std::abs(std::abs(wire.steer)-std::atan2(.247,.50-.185))<.001);
    CHECK(r.driver.steering_stats().curvature_limited==67);
    for(int i=0;i<65;++i) issue(v,0);
    CHECK(close(issue(v,0).body_speed,v));
    for(double x:{.001,-.002,.003}) CHECK(issue(x,w).body_speed==0);
    CHECK(close(issue(.1,0).body_speed,.1));
    CHECK(!r.driver.switch_log().requests && !r.driver.blocked());
    if(source==3) CHECK(r.driver.prepared_epoch()==1);
    r.board.faults=0x80;
    CHECK(issue(v,w).body_speed==0);
    r.board.faults=0;
    CHECK(issue(.1,0).body_speed==0);
  }
  std::cout<<"PASS bounded turns: 3 sources, forward/reverse, left/right, ramp, deadband, same epoch, estop\n";
}
void interruptions() {
  // Freeze each required stream independently while the others keep updating.
  // Wheel/steer pairs also have a 30 ms skew constraint.
  for (auto field:{&State::sys_at,&State::motion_at,&State::angles_at,
                   &State::wheels_at,&State::mode_at}) {
    Rig r;r.drive();
    const Time good=r.now;
    const bool coupled=field==&State::wheels_at || field==&State::angles_at;
    bool tripped=false;
    for (int delta:{16,14,1,23,21,24,1,1,19,17,23}) {
      r.tick(delta);r.board.*field=good;
      const bool stale=coupled ? r.now-good>30*ms : r.now-good>=motion_budget;
      CHECK(r.board.usable(r.now)==!stale);
      CHECK(r.board.fresh(r.now)==(r.now-good<(coupled?30*ms+1:timeout)));
      const Frame f=r.run();
      if (stale) {
        CHECK(tripped ? !f.id : zero(f));
        tripped=true;
      } else if (f.id) CHECK(f.id==0x111 && f.data[1]==200);
    }
    CHECK(tripped);
    for (int n=0;n<4;++n) {r.tick();CHECK(!r.run().id);}
    r.tick(20,.2,0,2);CHECK(r.run().data[1]==200);
  }
  for (bool missing_grant:{false,true}) {
    Rig r;r.drive();
    const auto req=r.req;
    const auto grant=r.grant;
    for(int i=0;i<12;++i) {
      r.tick();
      if(missing_grant) r.grant=grant; else r.req=req;
      auto f=r.run();
      CHECK(i==0?zero(f):!f.id);
    }
    r.tick();CHECK(!r.run().id);
    r.tick(20,.2,0,2);CHECK(r.run().data[1]==200);
  }
  Rig changing;
  for (int i=0;i<9;++i) {changing.tick(20,0,.2);changing.run();}
  CHECK(changing.driver.switch_log().requests==1);
  // Wrong steering feedback cannot confirm a reported pivot.
  changing.board.mode=Mode::pivot;
  for(int i=0;i<8;++i) {changing.tick(20,0,.2);CHECK(!changing.run().id);}
  CHECK(!changing.driver.switch_log().confirmed);
  changing.tick(20,0,.2);changing.grant.driving=false;
  CHECK(!changing.run().id && changing.driver.switch_log().aborted==1);
  const double a=std::atan2(.247,.185);
  changing.board.angle={-a,a,a,-a};
  for(int i=0;i<10;++i) {changing.tick(20,0,.2);CHECK(!changing.run().id);}
  std::cout<<"PASS interruptions: 5 independent feedback gaps, skew, jitter, command/grant loss, wrong angles and revocation during switch\n";
}
void switch_tolerance() {
  Config c;
  CHECK(c.valid() && c.switch_wheel_tolerance==c.stop);
  for (double bad:{.004,.030001,.031,.07,double(NAN),double(INFINITY)}) {
    c.switch_wheel_tolerance=bad;
    CHECK(!c.valid());
  }
  c.switch_wheel_tolerance=.007;
  CHECK(c.valid());
  c.switch_wheel_tolerance=.010;
  CHECK(c.valid());
  c.switch_wheel_tolerance=.030;
  CHECK(c.valid());
  const double a=std::atan2(c.front,c.track/2.);
  // Starting a switch still requires the original standstill gate.
  Rig waiting(c);
  waiting.board.speed[3]=.006;
  for(int i=0;i<15;++i) {waiting.tick(20,0,.2); CHECK(!waiting.run().id);}
  CHECK(!waiting.driver.switch_log().requests);
  for(bool teleop:{false,true}) for(bool to_pivot:{false,true})
    for(int wheel=0;wheel<4;++wheel) for(int mm_s=-31;mm_s<=31;++mm_s) {
      if(std::abs(mm_s)<=5) continue;
      const double speed=mm_s/1000.;
      Rig r(c);
      if(!to_pivot) {r.board.mode=Mode::pivot;r.board.angle={-a,a,a,-a};}
      auto step=[&](){
        r.tick(20,teleop||to_pivot?0:.1,!teleop&&to_pivot?.2:0);
        if(!teleop) return r.run();
        r.grant.source=3;r.grant.requested=to_pivot?2:1;
        return r.run();
      };
      for(int i=0;i<8;++i) CHECK(!step().id);
      CHECK(step().id==0x141 && r.driver.preparing());
      r.board.speed[wheel]=speed;
      r.board.changing=true;
      CHECK(!step().id && !r.board.still(r.now,c));
      if(std::abs(mm_s)>30) {
        CHECK(r.driver.blocked() && r.driver.switch_log().aborted==1);
        CHECK(r.driver.switch_log().abort_speed[wheel]==speed);
        continue;
      }
      r.board.mode=to_pivot?Mode::pivot:Mode::steer;
      r.board.changing=false;
      r.board.angle=to_pivot?Four{-a,a,a,-a}:Four{};
      for(int j=0;j<9;++j) CHECK(!step().id);
      CHECK(r.driver.preparing() && !r.driver.blocked() && !r.driver.prepared_epoch());
      r.board.speed[wheel]=.005;
      for(int i=0;i<5;++i) CHECK(!step().id);
      // A tolerable transient between ticks must restart the whole dwell.
      r.board.speed[wheel]=speed;r.driver.observe(r.board,r.now);
      r.board.speed[wheel]=0;
      for(int i=0;i<5;++i) {CHECK(!step().id);CHECK(r.driver.preparing());}
      CHECK(!step().id && r.driver.switch_log().confirmed==1);
      CHECK(r.driver.prepared_epoch()==(teleop?1u:0u));
    }
  // Recreate the reported switch-abort sample in FR/RR/RL/FL wire order.
  // It must only extend the wait, never confirm alignment or permit motion.
  Rig event(c);
  for(int i=0;i<9;++i) {event.tick(20,0,.2);CHECK(event.run().id==(i==8?0x141u:0u));}
  event.board.mode=Mode::pivot;
  event.board.angle={-a,a,a,-a};
  event.tick(20,0,.2);
  CHECK(event.board.receive({0x281,8,{0,8,0,0,0,4,0,0}},event.now,c));
  CHECK((event.board.speed==Four{0,.008,.004,0}));
  CHECK(!event.run().id && !event.driver.blocked() && event.driver.preparing());
  CHECK(!event.board.still(event.now,c) && !event.driver.switch_log().confirmed);
  for(int i=0;i<6;++i) {
    event.tick(20,0,.2);
    CHECK(event.board.receive({0x281,8,{}},event.now,c));
    CHECK(!event.run().id && event.driver.switch_log().confirmed==(i==5?1u:0u));
  }
  CHECK(!event.run().id);
  std::cout<<"PASS FR 8 RL 4 mm/s: wait only, normal standstill dwell required, no automatic motion\n";
  Rig long_wait(c);
  for(int i=0;i<9;++i) {long_wait.tick(20,0,.2);long_wait.run();}
  long_wait.board.speed[3]=.030;
  for(int i=0;i<150;++i) {long_wait.tick(20,0,.2);CHECK(!long_wait.run().id);}
  CHECK(long_wait.driver.blocked() && long_wait.driver.switch_log().timeouts==1);
  std::cout<<"PASS switch tolerance: 832 signed NAV/teleop cases, 6 through 31 mm/s, strict start, dwell, timeout\n";
}

// Narrow regression: a continuing, measured NAV arc may track a small slew.
void test_nav_tracking() {
  for(int scenario=0;scenario<25;++scenario) {
    Config c;c.forward=.1;c.reverse=.1;c.yaw=.2;c.switch_wheel_tolerance=.030;
    c.nav_track_small_corrections=scenario!=1;
    Rig r(c);
    const double v=scenario==2?-.08:.08;
    auto issue=[&](){
      if(scenario==12) r.grant.stamp-=ms;
      if(scenario==13) r.grant.received-=85*ms;
      if(scenario==17) r.req.frame_ok=false;
      return r.run();
    };
    r.tick(20,v);
    if(scenario==16)r.grant.source=2;
    Frame a=r.run();
    CHECK(a.id==0x111 && !zero(a));
    r.tick(20,v,.016);
    r.board.body_speed=v;
    r.board.speed.fill(v);
    switch(scenario) {
      case 3:r.board.body_speed=0;break;
      case 4:r.board.speed[1]=0;break;
      case 5:r.board.speed[2]=-.08;break;
      case 6:r.board.angle[3]=.090;break;
      case 7:r.req.w=.090;break;
      case 8:r.board.control=3;break;
      case 9:r.grant.estop=true;break;
      case 10:r.board.faults=0x80;break;
      case 11:r.req.x=r.req.w=0;break;
      case 14:r.board.angles_at-=85*ms;break;
      case 15:r.grant.latched=true;break;
      case 16:r.grant.source=2;break;
      case 18:r.board.changing=true;break;
      case 19:r.req.x=.10;break;
      case 20:r.req.x=.06; r.req.w=.015;break;
      case 21:r.board.angle[0]=-.025;break;
      case 22:r.grant.healthy=false;break;
      case 23:r.req.w=-.016;break;
      case 24:r.board.speed[0]=.8;break;
    }
    auto b=issue();
    const auto speed=(int16_t((b.data[0]<<8)|b.data[1]));
    if(scenario==0 || scenario==19 || scenario==23){
      CHECK(b.id==0x111 && speed==80);
      CHECK(r.driver.steering_stats().tracked==1);
      r.tick(20,0,0);CHECK(zero(issue()));
      r.tick(20,v,.016);auto restart=issue();
      CHECK(!restart.data[0] && !restart.data[1]);
    } else {
      CHECK(speed==0 && r.driver.steering_stats().tracked==0);
      if(scenario==12) CHECK(r.driver.steering_stats().unpaired_stops==1);
    }
  }
  std::cout<<"PASS 25 tracking & inhibit cases, including soft stop, takeover, reverse, stale pair and single-wheel error\n";
}

void teleop() {
  // Actual Gateway can publish nonzero as the very first joystick sample.
  for(bool pivot : {false,true}) {
    Rig r;
    auto issue=[&](bool zero_input=false) {
      r.tick(20,pivot||zero_input?0:.1,pivot&&!zero_input?.2:0);
      r.grant.source=3;r.grant.requested=pivot?2:1;
      return r.run();
    };
    if (pivot) {
      for(int i=0;i<8;++i) CHECK(!issue().id);
      CHECK(issue().id==0x141);
      r.board.mode=Mode::pivot;
      const auto a=std::atan2(.247,.185);
      r.board.angle={-a,a,a,-a};
    }
    for(int i=0;i<(pivot?6:7);++i) CHECK(!issue().id);
    CHECK(r.driver.prepared_epoch()==1);
    for(int i=0;i<11;++i) CHECK(!issue().id);
    auto motion=issue();
    CHECK(motion.id==0x111 && !zero(motion));
    CHECK(!r.run().id); // poll the same pair again
    r.board.speed.fill(.015);
    CHECK(!zero(issue()) && r.driver.prepared_epoch()==1);
    CHECK(zero(issue(true)));
    r.tick();r.grant.driving=false;CHECK(!r.run().id);
    CHECK(!r.driver.prepared_epoch() && !issue().id);
  }
  Rig parked;
  parked.board.mode=Mode::park;
  parked.tick();
  CHECK(parked.board.feedback_ok(parked.now) && !parked.board.sound(parked.now));
  CHECK(!parked.run().id);
  parked.board.changing=true;
  CHECK(!parked.board.feedback_ok(parked.now));
  Rig no_mode;
  for (int i=0;i<35;++i) {
    no_mode.tick();no_mode.grant.source=3;CHECK(!no_mode.run().id);
  }
  std::cout<<"PASS teleop: pre-alignment, post-alignment drain, movement, release, PARK and missing mode\n";
}

int main() {teleop();test_nav_tracking();switch_tolerance();protocol();geometry();bounded_arcs();safety();feedback();navigation();interruptions();}
