bool g_show_frames=false;
#include "../thermostat/comfortnet_node.h"
#include <cassert>
using namespace ctn;
int main(){
  auto &n = node();
  set_control_enabled(false);
  set_demand(CH_HEAT, 0x78);           // stale stage-2 wish while control is OFF
  assert(n.want[CH_HEAT].load()==0x78);
  set_control_enabled(true);           // re-enable must drop it
  assert(n.want[CH_HEAT].load()==0);
  set_demand(CH_HEAT, 0x3C);
  set_control_enabled(true);           // already on: keep fresh wishes
  assert(n.want[CH_HEAT].load()==0x3C);
  puts("REENABLE_OK");
}
