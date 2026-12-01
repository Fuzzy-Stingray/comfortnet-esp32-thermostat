bool g_show_frames=false;
#include "../thermostat/comfortnet_node.h"
#include <cassert>
int main(){ int ok=0;
  for(int mt=0;mt<256;++mt){ ctn::Out o; ctn::build(o,0xFF,1,2,0,0,0,uint8_t(mt),0x20,nullptr,0,"t");
    bool a=ctn::allowed_out(o); if(a) printf("allowed data mt %02X\n",mt); if((mt&0x7F)==0x03) assert(!a); ok++; }
  // checksum: rebuild a captured CTK02 poll ACK and compare
  const uint8_t id[17]={0x06,0,0,0x0c,0x01,0xe9,0x41,0x11,0x1d,0x01,0xbf,0xad,0x8a,0xe6,0x69,0x8a,0x52};
  ctn::Out o; ctn::build(o,0xFF,1,2,0,0,0,0x7B,0xA0,id,17,"t");
  printf("7B ack check bytes %02X %02X (log: 8D 04)\n",o.d[o.len-2],o.d[o.len-1]);
  assert(o.d[o.len-2]==0x8D && o.d[o.len-1]==0x04); printf("ALLOW_OK %d\n",ok); }
