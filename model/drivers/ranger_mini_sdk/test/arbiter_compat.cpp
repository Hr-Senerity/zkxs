#include "ranger_mini_sdk/arbiter_compat.hpp"
#include <iostream>
#include <stdexcept>

using namespace rm3;
using namespace rm3::bridge;
using Status=msg::ArbiterStatus;
#define CHECK(x) do {if (!(x)) throw std::runtime_error(std::to_string(__LINE__) + " " #x);} while (0)

void stop_circuit() {
  msg::DriveSafety s;
  s.board_feedback=s.board_online=s.state_fresh=s.chassis_fault_valid=true;
  map_stop(s,true,false,false);
  CHECK(!s.remote_estop_valid);
  map_stop(s,true,true,false);
  CHECK(s.remote_estop_valid && !s.remote_estop && s.body_estop_config_known &&
        !s.body_estop_configured && !s.body_estop_valid && !s.body_estop);
  s.chassis_fault=true;
  map_stop(s,true,true,false);
  CHECK(!s.remote_estop_valid);
  s.emergency_stop=true;
  map_stop(s,true,true,false);
  CHECK(s.remote_estop_valid && s.remote_estop && !s.body_estop_valid);
  map_stop(s,true,true,true);
  CHECK(!s.remote_estop_valid && s.emergency_stop);
  for (auto field:{&msg::DriveSafety::board_feedback,&msg::DriveSafety::board_online,
                   &msg::DriveSafety::state_fresh,&msg::DriveSafety::chassis_fault_valid}) {
    s.*field=false;
    map_stop(s,true,true,false);
    CHECK(!s.remote_estop_valid && s.emergency_stop);
    s.*field=true;
  }
  map_stop(s,false,true,false);
  CHECK(!s.remote_estop_valid && !s.body_estop_config_known);
}

void track_stop_feedback() {
  constexpr Time t=5000*ms;
  const Config cfg;
  for (auto mode:{Mode::park,Mode::steer,Mode::pivot}) {
    State s;
    s.mode=mode; s.changing=false;
    s.motion_at=s.angles_at=s.wheels_at=s.mode_at=t;
    msg::DriveSafety m;
    m.board_feedback=m.board_online=m.state_fresh=m.chassis_fault_valid=true;
    m.mode_valid=m.standstill_valid=true;
    FeedbackFlags flags{true,true,true,false,false,false};
    auto report=[&](uint8_t system, uint8_t bits) {
      CHECK(s.receive({0x211,8,{system,0,1,0,0,0,0,bits}},t,cfg));
      m.emergency_stop=s.estop();
      m.chassis_fault=s.chassis_fault();
      map_feedback(m,s,t,flags);
    };
    report(0,0x80);
    CHECK(m.healthy && !m.chassis_fault && m.remote_estop_valid && m.remote_estop);
    CHECK(!m.body_estop_configured && !m.body_estop && !s.sound(t));
    for (auto field:{&FeedbackFlags::verified,&FeedbackFlags::live,&FeedbackFlags::interrupted,
                     &FeedbackFlags::link_loss,&FeedbackFlags::blocked}) {
      flags.*field=!(flags.*field);
      report(0,0x80);
      CHECK(!m.healthy && m.emergency_stop);
      flags.*field=!(flags.*field);
    }
    report(0,0x84);
    CHECK(m.chassis_fault && !m.healthy && m.emergency_stop);
    report(1,0x80);
    CHECK(m.chassis_fault && !m.healthy && m.emergency_stop);
    report(0,0);
    CHECK(m.healthy && m.remote_estop_valid && !m.remote_estop && !m.emergency_stop);
    map_feedback(m,s,t+motion_budget,flags);
    CHECK(!m.healthy);
  }
}

int main() {
  stop_circuit();
  track_stop_feedback();
  Status idle;
  idle.drive_healthy=idle.health_fresh=idle.standstill_confirmed=true;
  idle.state=Status::LOCKED;
  idle.lease_epoch=50;
  Status waiting=idle;
  waiting.lease_epoch=51; waiting.source=3;
  waiting.state=Status::WAITING_FOR_STOP;
  Status active=waiting;
  active.state=Status::DRIVING;
  constexpr Time t=5000*ms;
  for(auto wire:{0,2}) for (bool early:{false,true}) {
    const int mode=wire==0?1:2;
    ModeSession session;
    CHECK(session.observe(idle,t,t)==0);
    if (early) {
      CHECK(session.select(wire,t+ms,t+ms));
      CHECK(!session.observe(idle,t+5*ms,t+5*ms));
    }
    CHECK(session.observe(waiting,t+20*ms,t+20*ms)==(early?mode:0));
    if (!early) CHECK(session.select(wire,t+21*ms,t+21*ms));
    CHECK(session.observe(active,t+40*ms,t+40*ms)==mode);
    Status released=idle; released.lease_epoch=51;
    CHECK(!session.observe(released,t+60*ms,t+60*ms));
    CHECK(!session.select(wire,t+40*ms,t+65*ms));
    CHECK(!session.observe(active,t+70*ms,t+70*ms));
  }
  // An intervening revocation or gap consumes even a queued one-shot.
  for(bool gap:{false,true}) {
    ModeSession r;
    CHECK(!r.observe(idle,t,t));
    CHECK(r.select(0,t+ms,t+ms));
    if(!gap) {
      Status cancelled=idle;cancelled.lease_epoch=51;
      CHECK(!r.observe(cancelled,t+2*ms,t+2*ms));
      auto next=waiting;next.lease_epoch=52;
      CHECK(!r.observe(next,t+3*ms,t+3*ms));
    } else {
      CHECK(!r.observe(waiting,t+85*ms,t+85*ms));
    }
  }
  ModeSession m;
  CHECK(!m.select(2,t,t));
  CHECK(!m.observe(idle,t,t));
  CHECK(!m.select(1,t+ms,t+ms)); // crab
  CHECK(!m.observe(idle,t+2*ms,t+2*ms));
  CHECK(!m.select(2,t+3*ms,t+100*ms)); // stale DDS stamp
  CHECK(!m.observe(idle,t+110*ms,t+110*ms));
  CHECK(m.select(2,t+112*ms,t+112*ms));
  CHECK(!m.select(0,t+113*ms,t+113*ms)); // conflicting request
  CHECK(!m.observe(waiting,t+120*ms,t+120*ms));
  CHECK(!m.observe(active,t+140*ms,t+140*ms));
  std::cout<<"PASS standard single circuit, mode ordering, replay, conflict and revoke\n";
}
