bool g_show_frames=false;
#include "../thermostat/comfortnet_node.h"
#include <cassert>
int main(){ int ok=0;
  for(int mt=0;mt<256;++mt){ ctn::Out o; ctn::build(o,0xFF,1,2,0,0,0,uint8_t(mt),0x20,nullptr,0,"t");
    bool a=ctn::allowed_out(o); if(a) printf("allowed data mt %02X\n",mt); if((mt&0x7F)==0x03) assert(!a); ok++; }
  // checksum: build a node-ID reply with an example ID and compare with the expected check bytes
  // (verified independently with the Fletcher rule in docs/PROTOCOL.md; the original test used a
  //  real CTK02 capture and matched its logged bytes)
  const uint8_t id[17]={0x06,0,0,0x0c,0x01,0,0,0,0,0x01,0,0,0,0,0,0,0x01};
  ctn::Out o; ctn::build(o,0xFF,1,2,0,0,0,0x7B,0xA0,id,17,"t");
  printf("7B ack check bytes %02X %02X (expected C3 4B)\n",o.d[o.len-2],o.d[o.len-1]);
  assert(o.d[o.len-2]==0xC3 && o.d[o.len-1]==0x4B); printf("ALLOW_OK %d\n",ok); }
