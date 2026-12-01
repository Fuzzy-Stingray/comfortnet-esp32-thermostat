#include "../thermostat/comfortnet_control.h"
#include <cassert>
#include <cstdio>
using namespace ctl;
int main(){
  Stager s; Demands d;
  // heat, room 2F below -> stage 1 first, stage 2 only after 60 s
  d=s.update(Call::HEAT,70,68,5,0,0); assert(d.heat==STAGE1 && d.cool==0);
  d=s.update(Call::HEAT,70,68,5,0,59); assert(d.heat==STAGE1);
  d=s.update(Call::HEAT,70,68,5,0,60); assert(d.heat==STAGE2);
  // room close to setpoint -> back to stage 1
  d=s.update(Call::HEAT,70,69.6f,5,0,90); assert(d.heat==STAGE1);
  // idle -> off
  d=s.update(Call::OFF,70,70.5f,5,0,120); assert(d.heat==0&&d.cool==0&&d.fan==0);
  // new heat call 1F below -> stage 1, then after 30 min -> stage 2
  d=s.update(Call::HEAT,70,69,5,0,200); assert(d.heat==STAGE1);
  d=s.update(Call::HEAT,70,69,5,0,200+1799); assert(d.heat==STAGE1);
  d=s.update(Call::HEAT,70,69,5,0,200+1800); assert(d.heat==STAGE2);
  // heat -> cool immediately: changeover wait 300 s
  d=s.update(Call::COOL,74,76,5,0,2100); assert(d.heat==0&&d.cool==0);
  d=s.update(Call::COOL,74,76,5,0,2399); assert(d.cool==0);
  d=s.update(Call::COOL,74,76,5,0,2400); assert(d.cool==STAGE1&&d.heat==0);
  d=s.update(Call::COOL,74,76,5,0,2460); assert(d.cool==STAGE2&&d.heat==0);
  d=s.update(Call::COOL,74,74.4f,5,0,2470); assert(d.cool==STAGE1);
  // stale sensor -> stop
  d=s.update(Call::COOL,74,76,700,0,2500); assert(d.cool==0&&d.heat==0);
  d=s.update(Call::HEAT,70,NAN,5,0,3500); assert(d.heat==0);
  // emergency heat
  s.s.emergency_heat=true; d=s.update(Call::HEAT,70,69.5f,5,0,4000); assert(d.backup==STAGE1&&d.heat==0);
  s.s.emergency_heat=false;
  // fan
  d=s.update(Call::OFF,70,70,5,0x96,4100); assert(d.fan==0x96&&d.heat==0);
  d=s.update(Call::FAN,70,70,5,0,4200); assert(d.fan==0x64);
  d=s.update(Call::HEAT,70,69.5f,5,0x32,4300); assert(d.fan==0x32&&d.heat==STAGE1);
  // rejoin restarts the call in stage 1
  { Stager r; Demands e; r.update(Call::HEAT,70,66,5,0,0); e=r.update(Call::HEAT,70,66,5,0,100); assert(e.heat==STAGE2);
    r.rejoined(200); e=r.update(Call::HEAT,70,66,5,0,201); assert(e.heat==STAGE1);
    e=r.update(Call::HEAT,70,66,5,0,260); assert(e.heat==STAGE2); }
  puts("STAGER_OK");
}
