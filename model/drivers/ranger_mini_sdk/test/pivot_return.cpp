// Synthetic timestamps, no ROS, no network, no hardware I/O.
#include <stdexcept>
#include <string>
#define CHECK(x) do {if (!(x)) throw std::runtime_error(std::to_string(__LINE__) + " " #x);} while (0)
#include <cmath>
#include <iostream>
#include "ranger_mini_sdk/core.hpp"
using namespace rm3;
void run(int sign,bool fail){
 Config cfg;cfg.forward=cfg.reverse=.1;cfg.yaw=.2;cfg.nav_track_small_corrections=true;cfg.switch_wheel_tolerance=.03;
 Controller c(cfg);
 State s;s.system=0;s.control=1;s.changing=false;s.mode=Mode::steer;
 Command cmd;Origin o;Grant g;
 int until=-1,count=0,spin=0,drive=0;
 Mode dest=Mode::unknown;
 for(int k=0;k<6500;k+=2){
  auto t=(10000+k)*ms;
  if(k%20==0){
   if(until>0 && k>=until){
    s.changing=false;s.mode=dest;until=-1;
    const auto a=std::atan2(.247,.185);
    if(dest==Mode::pivot)s.angle={-a,a,a,-a};else s.angle={};
    if(fail)s.angle[2]=0;
   }
   s.sys_at=s.motion_at=s.mode_at=s.angles_at=s.wheels_at=t;
   s.speed.fill(0.);
   if(!s.changing && s.mode==Mode::pivot && k<2550 && spin)s.speed={.04,-.04,.04,-.04};
  }
  if(k%10==0){
   g={t,t,41,1,true,true,true,false,false};
   if(k<2850||k%40==0)o.stamp=t;
   o.pair=o.received=t;o.source="zkxs_velocity_arbiter/41/1";
   cmd={t,t,true,(k>=2880&&k<6000)?.07:0.,0.,(k>=300&&k<2500)?.12*sign:0.};
  }
  const auto f=c.step_guarded(s,cmd,g,o,t,t).frame;
  if(!f.id)continue;
  if(f.id==0x141){
   CHECK(!s.changing && s.still(t,cfg) && count<2);
   dest=static_cast<Mode>(f.data[0]);++count;
   CHECK(dest==(count==1?Mode::pivot:Mode::steer));
   s.changing=true;until=k+620;
  }else{
   CHECK(f.id==0x111);
   if(f.data==Frame{}.data)continue;
   CHECK(!s.changing && !fail);
   int vx=int16_t(f.data[0]*256+f.data[1]),w=int16_t(f.data[2]*256+f.data[3]);
   if(w){CHECK(s.mode==Mode::pivot && !vx && sign*w>0 && k<2500 && c.switch_log().confirmed==1);++spin;}
   if(vx){CHECK(s.mode==Mode::steer && !w && vx>0 && k>=2880 && c.switch_log().confirmed==2);++drive;}
  }
 }
 if(fail)CHECK(!spin && !drive && c.blocked() && c.switch_log().timeouts==1);
 else CHECK(spin>20 && drive>20 && count==2 && !c.blocked());
 std::cout<<"SDK_OK sign="<<sign<<" missing_angle="<<fail<<" spin="<<spin<<" drive="<<drive<<" confirmed="<<c.switch_log().confirmed<<"\n";
}
int main(){run(1,false);run(-1,false);run(1,true);}
