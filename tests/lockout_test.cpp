// Cooling-lockout fail-safe: mirrors the logic in the YAML 1 s control loop.
bool g_show_frames=false;
#include <cstdint>
int64_t esp_timer_get_time(){ return 0; }
#include "../thermostat/comfortnet_monitor.h"
#include <cassert>
#include <cstdio>
// mirrors the YAML lockout logic
static bool locked = true;
static void step(float od_f, float od_age, float lock_f=55) {
  const bool od_fresh = !std::isnan(od_f) && !std::isnan(od_age) && od_age < 600.0f;
  if (!od_fresh) locked = true;
  else if (od_f < lock_f) locked = true;
  else if (od_f >= lock_f + 2.0f) locked = false;
}
int main(){
  float a = cn::outdoor_age_s(); assert(std::isnan(a));       // no reading yet
  step(NAN, NAN); assert(locked);                              // boot: locked
  step(70, 5); assert(!locked);                                // warm, fresh: unlocked
  step(56, 5); assert(!locked);                                // hysteresis band keeps state
  step(54, 5); assert(locked);
  step(56, 5); assert(locked);                                 // needs 57 to unlock
  step(57, 5); assert(!locked);
  step(70, 601); assert(locked);                               // stale reading: locked
  puts("LOCKOUT_OK");
}
