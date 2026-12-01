bool g_show_frames=false;
#include "../thermostat/comfortnet_node.h"
#include <cassert>
using namespace ctn;
static Out mk(uint8_t b3,uint8_t b4,std::initializer_list<uint8_t> p){Out o; uint8_t q[8]; int n=0; for(auto x:p) q[n++]=x; build(o,0xFF,1,2,b3,b4,0,0x03,0x20,q,n,"t"); return o;}
int main(){
  assert(!allowed_out(mk(1,0x64,{0x64,0,0x60,0x3C}),false));
  assert( allowed_out(mk(1,0x64,{0x64,0,0x60,0x3C}),true));
  assert( allowed_out(mk(1,0x64,{0x64,0,0x60,0x00}),false));   // stop always allowed
  assert(!allowed_out(mk(1,0x65,{0x64,0,0x60,0x3C}),true));    // header/cmd mismatch
  assert(!allowed_out(mk(1,0x64,{0x64,0,0x60,0xC9}),true));    // > 100 %
  assert(!allowed_out(mk(1,0x64,{0x64,0,0x30,0x3C}),true));    // wrong refresh byte
  assert( allowed_out(mk(1,0x66,{0x66,0,0x60,0x00,0x64}),true)); // manual fan
  assert(!allowed_out(mk(1,0x66,{0x66,0,0x60,0x02,0x64}),true)); // fan "heat" mode is the heat pump's job
  assert( allowed_out(mk(2,0x05,{0x62,0,0x60,0x3C}),true));     // dehumidify
  assert(!allowed_out(mk(1,0x62,{0x62,0,0x60,0x3C}),true));
  assert(!allowed_out(mk(1,0x68,{0x68,0,0x60,0x3C}),true));     // defrost: not ours
  puts("CTL_ALLOW_OK");
}
