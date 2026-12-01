#pragma once
// Thermostat staging and safety logic - control-v1.
//
// ESPHome's built-in `thermostat` climate decides WHEN to heat, cool or idle
// (setpoints, the cycle differential and minimum run / off times). This file
// turns that decision into ComfortNet demands, the way the CTK02 does:
//   * stage 1 = 0x3C (30 %), stage 2 = 0x78 (60 %), for heat and for cool
//   * stage 2 when the room is far from the setpoint, or the call has run long
//   * back to stage 1 once the room is close to the setpoint
//   * emergency heat: backup heat (0x67) instead of the heat pump
//   * manual fan speeds as the CTK02 sends them (25 / 50 / 75 %)
// Safety:
//   * no valid room temperature for `sensor_timeout_s` -> every demand OFF
//   * heat <-> cool changeover waits `changeover_s` with both OFF
//   * heat and cool are never both non-zero (also enforced again in the node)
// Pure C++ with no ESPHome dependencies, so it is unit-tested on a PC.
#include <cmath>
#include <cstdint>

namespace ctl {

enum class Call { OFF = 0, HEAT, COOL, FAN };

struct Settings {
  float stage2_delta_f = 2.0f;       // room this far from setpoint -> stage 2 at once
  float stage2_after_min = 30.0f;    // stage 1 running this long without reaching setpoint -> stage 2
  float stage1_min_s = 60.0f;        // every call starts in stage 1 and stays there at least this long
  float stage2_release_f = 0.5f;     // stage 2 drops back to stage 1 within this of the setpoint
  float changeover_s = 300.0f;       // pause between heating and cooling
  float sensor_timeout_s = 600.0f;   // no fresh temperature this long -> stop
  bool emergency_heat = false;       // heat with backup heat (strips) instead of the heat pump
};

struct Demands {
  uint8_t heat = 0, cool = 0, fan = 0, backup = 0;
  const char *reason = "idle";
  bool operator==(const Demands &o) const {
    return heat == o.heat && cool == o.cool && fan == o.fan && backup == o.backup;
  }
};

constexpr uint8_t STAGE1 = 0x3C, STAGE2 = 0x78;

class Stager {
 public:
  Settings s;

  // call: what ESPHome's thermostat is doing right now.
  // setpoint_f / room_f: degrees F (setpoint for the active call).
  // temp_age_s: seconds since the room temperature last updated (NAN = never).
  // fan_manual: 0 = auto, else the manual fan demand byte (0x32 / 0x64 / 0x96).
  // now_s: monotonic seconds.
  Demands update(Call call, float setpoint_f, float room_f, float temp_age_s, uint8_t fan_manual, double now_s) {
    Demands d;
    d.fan = fan_manual;
    const bool temp_ok = !std::isnan(room_f) && !std::isnan(temp_age_s) && temp_age_s <= s.sensor_timeout_s &&
                         room_f > 32.0f && room_f < 110.0f;
    // No usable room temperature: never heat or cool. (The ESPHome thermostat usually goes idle
    // on its own when the sensor is NaN, so report it whenever the call isn't fan-only.)
    if (!temp_ok && call != Call::FAN) {
      end_calls(now_s);
      d.reason = "NO ROOM TEMPERATURE - stopped";
      return d;
    }
    if (call == Call::FAN && fan_manual == 0) d.fan = 0x64;  // fan-only mode with auto fan -> 50 %

    if (call == Call::HEAT) {
      if (cool_on_) end_calls(now_s);
      if (now_s - last_cool_off_s_ < s.changeover_s) { d.reason = "changeover wait (was cooling)"; return d; }
      if (!heat_on_) { heat_on_ = true; heat_start_s_ = now_s; stage2_ = false; }
      if (s.emergency_heat != heat_emerg_) {   // switched heat source mid-call: start over in stage 1
        heat_emerg_ = s.emergency_heat; heat_start_s_ = now_s; stage2_ = false;
      }
      const float below = setpoint_f - room_f;
      if (!stage2_ && now_s - heat_start_s_ >= s.stage1_min_s &&
          (below >= s.stage2_delta_f || now_s - heat_start_s_ >= s.stage2_after_min * 60.0)) stage2_ = true;
      if (stage2_ && below <= s.stage2_release_f) { stage2_ = false; heat_start_s_ = now_s; }
      if (s.emergency_heat) {
        d.backup = stage2_ ? STAGE2 : STAGE1;
        d.reason = stage2_ ? "emergency heat stage 2" : "emergency heat";
      } else {
        d.heat = stage2_ ? STAGE2 : STAGE1;
        d.reason = stage2_ ? "heat stage 2" : "heat stage 1";
      }
      return d;
    }
    if (call == Call::COOL) {
      if (heat_on_) end_calls(now_s);
      if (now_s - last_heat_off_s_ < s.changeover_s) { d.reason = "changeover wait (was heating)"; return d; }
      if (!cool_on_) { cool_on_ = true; cool_start_s_ = now_s; stage2_ = false; }
      const float above = room_f - setpoint_f;
      if (!stage2_ && now_s - cool_start_s_ >= s.stage1_min_s &&
          (above >= s.stage2_delta_f || now_s - cool_start_s_ >= s.stage2_after_min * 60.0)) stage2_ = true;
      if (stage2_ && above <= s.stage2_release_f) { stage2_ = false; cool_start_s_ = now_s; }
      d.cool = stage2_ ? STAGE2 : STAGE1;
      d.reason = stage2_ ? "cool stage 2" : "cool stage 1";
      return d;
    }
    end_calls(now_s);
    d.reason = call == Call::FAN ? "fan only" : (fan_manual ? "idle, fan on" : "idle");
    return d;
  }

  bool stage2() const { return stage2_; }
  // The bus connection (re)started: the equipment isn't running our call, so any call in
  // progress starts over in stage 1 (stage-1 minimum applies again).
  void rejoined(double now_s) {
    if (heat_on_) heat_start_s_ = now_s;
    if (cool_on_) cool_start_s_ = now_s;
    stage2_ = false;
  }

 private:
  bool heat_emerg_ = false;
  bool heat_on_ = false, cool_on_ = false, stage2_ = false;
  double heat_start_s_ = 0, cool_start_s_ = 0;
  double last_heat_off_s_ = -1e9, last_cool_off_s_ = -1e9;
  void end_calls(double now_s) {
    if (heat_on_) last_heat_off_s_ = now_s;
    if (cool_on_) last_cool_off_s_ = now_s;
    heat_on_ = cool_on_ = stage2_ = false;
  }
};

inline Stager &stager() { static Stager st; return st; }

}  // namespace ctl
