bool g_show_frames=false;
#include "esphome_log.h"
#include <string>
#include <cmath>
#include "../thermostat/comfortnet_node.h"
// every lambda used in thermostat-node.yaml
void yaml(){
  ctn::start(std::string("auto")); ctn::service(std::string("12:00:00"), true); ctn::summary();
  bool j=ctn::joined(); std::string s=ctn::status()+ctn::mac_string(); float f=ctn::seconds_since_poll(); (void)j;(void)s;(void)f;
  ctn::rejoin(); ctn::node().enabled=false; ctn::node().requests_enabled=true;
  float a=ctn::node().st.reply.avg_us()/1000.0f + ctn::node().st.polls + ctn::node().st.joins + ctn::node().st.drops
         + ctn::node().st.resends + ctn::node().st.blocked + ctn::node().st.late_tx + ctn::node().st.echoes; (void)a;
  float o=cn::monitor().outdoor_f; (void)o; cn::monitor().mark("x"); cn::monitor().summary(0);
}
