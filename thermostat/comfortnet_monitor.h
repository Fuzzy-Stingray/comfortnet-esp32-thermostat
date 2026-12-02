#pragma once
// ComfortNet / ClimateTalk RECEIVE-ONLY bus monitor for ESPHome (ESP-IDF).
// Equipment: Goodman MBVC2000AA-1AD (network coordinator, addr 0xFF),
//            CTK02AA thermostat (node type 0x01, addr 0x01 in our captures),
//            DSZC180361AE heat pump (node type 0x05, addr 0x02 in our captures).
//
// What this adds over uart debug:
//  * every byte is timestamped ON THE ESP32 (esp_timer, microseconds), so
//    poll -> reply turnaround and bus gaps are measured on the wire, not by
//    when a log line reached the PC over Wi-Fi;
//  * complete frames are logged one per line (still "<<< AA:BB:..." so the
//    project's replay tools keep working);
//  * events: unanswered polls, coordinator retries/probing, re-registration,
//    session-ID changes, every control command, and any change in any data
//    payload (status, sensor data, defrost/aux bits) with the changed bytes;
//  * a summary every 60 s and Home Assistant sensors.
//
// NO TRANSMIT: the UART driver is installed with no TX pin, a zero-size TX
// buffer, and nothing in this file ever calls uart_write_bytes().
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#ifndef CN_NATIVE_TEST
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#endif

namespace cn {

static const char *const TAG = "cn";        // events, summaries
static const char *const TAGF = "cn.frame";  // raw frames

constexpr int RX_GPIO = 16;
constexpr uint32_t BYTE_US = 1042;     // 10 bits per byte at 9600 8N1
constexpr int64_t POLL_TIMEOUT_US = 1000000;  // no frame at all within 1 s = unanswered
constexpr int64_t PARTIAL_RESET_US = 200000;  // drop half-frames after 200 ms idle
constexpr int64_t SUMMARY_US = 60000000;      // summary every 60 s
constexpr size_t MAX_FRAME = 267;             // 10 header + <=255 payload + 2 checksum

struct Frame {
  int64_t last_us = 0;  // time the last byte finished arriving
  uint16_t len = 0;
  uint8_t d[MAX_FRAME] = {};
  int64_t start_us() const { return last_us - int64_t(len) * BYTE_US; }  // est. first start bit
};

inline bool checksum_ok(const uint8_t *d, size_t n) {
  unsigned a = 0xAA, b = 0;
  for (size_t i = 0; i < n; ++i) { a = (a + d[i]) % 255u; b = (b + a) % 255u; }
  return a == 0 && b == 0;
}

// Same framing rules as the decoder in this project's earlier bench prototype
// (GoodmanStandalone v2.0, MIT), plus per-byte timestamps.
class Decoder {
 public:
  uint32_t good = 0, bad = 0, dropped = 0;
  template <class F> void feed(uint8_t b, int64_t ts, F &&emit) {
    if (used_ == CAP) { shift(1); ++dropped; }
    buf_[used_] = b; ts_[used_] = ts; ++used_;
    decode(emit);
  }
  void reset_partial() { dropped += used_; used_ = 0; }
  size_t pending() const { return used_; }
  int64_t last_ts() const { return used_ ? ts_[used_ - 1] : 0; }

 private:
  static constexpr size_t CAP = MAX_FRAME * 2;
  uint8_t buf_[CAP] = {};
  int64_t ts_[CAP] = {};
  size_t used_ = 0;
  void shift(size_t n) {
    if (n >= used_) { used_ = 0; return; }
    memmove(buf_, buf_ + n, used_ - n);
    memmove(ts_, ts_ + n, (used_ - n) * sizeof(int64_t));
    used_ -= n;
  }
  template <class F> void decode(F &&emit) {
    while (used_ >= 10) {
      if ((buf_[2] != 0x00 && buf_[2] != 0x02) || (buf_[8] != 0x20 && buf_[8] != 0xA0)) {
        shift(1); ++dropped; continue;
      }
      const size_t n = 12u + buf_[9];
      if (used_ < n) return;
      if (checksum_ok(buf_, n)) {
        Frame f; f.len = uint16_t(n); memcpy(f.d, buf_, n); f.last_us = ts_[n - 1];
        ++good; emit(f); shift(n);
      } else { ++bad; ++dropped; shift(1); }
    }
  }
};

inline void to_hex(const uint8_t *d, size_t n, char *out, size_t cap) {
  static const char hx[] = "0123456789ABCDEF";
  size_t at = 0;
  for (size_t i = 0; i < n && at + 4 < cap; ++i) {
    if (i) out[at++] = ':';
    out[at++] = hx[d[i] >> 4]; out[at++] = hx[d[i] & 15];
  }
  out[at] = 0;
}

inline const char *mt_name(uint8_t mt) {
  // Names follow published ClimateTalk listings; treat as labels, not proof.
  switch (mt & 0x7F) {
    case 0x00: return "R2R/poll";
    case 0x01: return "get-config";
    case 0x02: return "get-status";
    case 0x03: return "control";
    case 0x05: return "msg-0x05";
    case 0x07: return "get-sensor";
    case 0x10: return "shared-data-0x10";
    case 0x14: return "node-list";
    case 0x79: return "discovery";
    case 0x7A: return "set-address";
    case 0x7B: return "get-node-id";
    case 0x7D: return "shared-data-sector";
    default: return nullptr;
  }
}

inline const char *node_name(uint8_t addr) {
  switch (addr) {
    case 0x00: return "unassigned/broadcast";
    case 0x01: return "thermostat";
    case 0x02: return "heat-pump";
    case 0xFF: return "air-handler/coordinator";
    default: return "addr";
  }
}

struct Latency {
  uint32_t n = 0, min_us = UINT32_MAX, max_us = 0, last_us = 0;
  uint64_t sum_us = 0;
  uint32_t hist[8] = {};  // <5, <10, <20, <50, <100, <200, <300, >=300 ms
  void add(int64_t v) {
    if (v < 0) v = 0;
    const uint32_t u = uint32_t(v);
    ++n; sum_us += u; last_us = u;
    if (u < min_us) min_us = u;
    if (u > max_us) max_us = u;
    static const uint32_t edges[7] = {5000, 10000, 20000, 50000, 100000, 200000, 300000};
    int i = 0; while (i < 7 && u >= edges[i]) ++i;
    ++hist[i];
  }
  uint32_t avg_us() const { return n ? uint32_t(sum_us / n) : 0; }
};

struct Node {
  uint32_t polls = 0, replies = 0, unanswered = 0, consec_unanswered = 0, max_consec = 0;
  uint32_t data_sent = 0, acks_sent = 0;
  int64_t last_poll_us = 0, last_heard_us = 0;
  uint32_t last_poll_gap_ms = 0, max_poll_gap_ms = 0, window_max_poll_gap_ms = 0;
  Latency reply, window_reply, ack;
  std::vector<uint8_t> session;
};

class Monitor {
 public:
  std::map<uint8_t, Node> nodes;
  uint32_t frames = 0, data_frames = 0, not_acked = 0, marks = 0;
  uint32_t max_gap_ms = 0, window_max_gap_ms = 0;
  int64_t last_frame_us = 0;
  std::string last_command = "none yet";
  std::string last_sensor_87 = "none yet";
  // Decoded values (see findings/climatetalk-spec-decodes.md and github-resources.md)
  float outdoor_f = NAN;            // heat pump sensor reply (0x87)
  int64_t outdoor_us = 0;           // when outdoor_f was last received (esp_timer us; 0 = never)
  float ah_cfm = NAN;               // air handler status bytes 12-13
  float ah_fan_pct = NAN;           // air handler fan demand actual
  float hp_heat_actual = NAN;       // heat pump compressor capacity actually running, heat (status d[5])
  float hp_cool_actual = NAN;       // same, cooling (status d[6])
  bool hp_defrost = false;          // heat pump reports defrost
  uint8_t ah_fault_crit = 0, ah_fault_minor = 0;   // air handler status bytes 0/1 (0 = no fault)
  uint8_t hp_fault_crit = 0, hp_fault_minor = 0;   // heat pump status bytes 0/1
  float stat_dehum_pct = 0;         // thermostat's last dehumidify command (0x62)
  float ah_dehum_pct = NAN, ah_dehum_actual = NAN;   // air handler status d[11] / d[19]
  float hp_dehum_pct = NAN, hp_dehum_actual = NAN;   // heat pump status d[4] / d[11]
  std::string ah_fan_mode = "unknown";
  bool defrost = false, aux_heat = false, emergency_heat = false;
  float stat_demand_pct = 0;        // thermostat's current heat/cool/backup demand
  std::string stat_mode = "idle";
  std::string wall = "--:--:--";
  bool log_all = true;

  void on_frame(const Frame &f) {
    const uint8_t dst = f.d[0], src = f.d[1], mt = f.d[7], cls = f.d[8], plen = f.d[9];
    const uint8_t *p = f.d + 10;
    const int64_t start = f.start_us();
    int64_t gap = last_frame_us ? start - last_frame_us : 0;
    if (gap < 0) gap = 0;
    ++frames;
    const uint32_t gap_ms = uint32_t(gap / 1000);
    if (last_frame_us) {
      if (gap_ms > max_gap_ms) max_gap_ms = gap_ms;
      if (gap_ms > window_max_gap_ms) window_max_gap_ms = gap_ms;
      if (gap_ms >= 5000) ESP_LOGW(TAG, "[%s] BUS WAS SILENT %u.%01u s before this frame", wall.c_str(), unsigned(gap_ms / 1000), unsigned(gap_ms % 1000 / 100));
    }
    nodes[src].last_heard_us = f.last_us;
    last_frame_us = f.last_us;

    // ---- raw frame line (compatible with tools/trace_summary.py & replay_audit.py)
    const bool is_poll = cls == 0xA0 && mt == 0x00 && src == 0xFF && dst != 0x00;
    if (log_all || cls == 0x20) {
      char hx[MAX_FRAME * 3 + 4];
      to_hex(f.d, f.len, hx, sizeof(hx));
      const uint32_t ms = uint32_t(f.last_us / 1000);
      ESP_LOGD(TAGF, "t=%lu.%03lums gap=%lu.%01lums <<< %s", (unsigned long)ms,
               (unsigned long)(f.last_us % 1000), (unsigned long)(gap / 1000),
               (unsigned long)(gap % 1000 / 100), hx);
    }

    // ---- poll / reply bookkeeping
    if (poll_pending_) {
      Node &n = nodes[poll_addr_];
      if (src == poll_addr_) {
        n.replies++; n.consec_unanswered = 0;
        n.reply.add(start - poll_end_us_); n.window_reply.add(start - poll_end_us_);
      } else {
        unanswered(n, src);
      }
      poll_pending_ = false;
    }
    if (ack_pending_) {
      if (cls == 0xA0 && src == ack_to_ && dst == ack_from_) {
        nodes[src].ack.add(start - ack_end_us_);
        nodes[src].acks_sent++;
      } else {
        ++not_acked;
        ESP_LOGI(TAG, "[%s] data %02X->%02X mt=%02X was not immediately ACKed (next frame %02X->%02X)",
                 wall.c_str(), ack_from_, ack_to_, ack_mt_, src, dst);
      }
      ack_pending_ = false;
    }
    if (is_poll) {
      Node &n = nodes[dst];
      if (n.polls == 0 && dst != 0x01 && dst != 0x02)
        ESP_LOGI(TAG, "[%s] coordinator probing address %02X", wall.c_str(), dst);
      if (n.last_poll_us) {
        n.last_poll_gap_ms = uint32_t((f.last_us - n.last_poll_us) / 1000);
        if (n.last_poll_gap_ms > n.max_poll_gap_ms) n.max_poll_gap_ms = n.last_poll_gap_ms;
        if (n.last_poll_gap_ms > n.window_max_poll_gap_ms) n.window_max_poll_gap_ms = n.last_poll_gap_ms;
        if (n.consec_unanswered > 0)
          ESP_LOGW(TAG, "[%s] coordinator re-polled %02X (%s) after %lu ms (unanswered run=%lu)", wall.c_str(),
                   dst, node_name(dst), (unsigned long)n.last_poll_gap_ms, (unsigned long)n.consec_unanswered);
      }
      n.polls++; n.last_poll_us = f.last_us;
      poll_pending_ = true; poll_addr_ = dst; poll_end_us_ = f.last_us;
    }
    if (cls == 0x20 && dst != 0x00 && src != 0x00) {
      ack_pending_ = true; ack_from_ = src; ack_to_ = dst; ack_mt_ = mt; ack_end_us_ = f.last_us;
      nodes[src].data_sent++;
    }

    // ---- session ID carried in every 17-byte A0 frame (bytes 3..16)
    if (cls == 0xA0 && plen == 0x11) {
      std::vector<uint8_t> id(p + 3, p + 17);
      Node &n = nodes[src];
      if (n.session != id) {
        char hx[64]; to_hex(id.data(), id.size(), hx, sizeof(hx));
        ESP_LOGI(TAG, "[%s] %s %02X session id %s %s", wall.c_str(), node_name(src), src,
                 n.session.empty() ? "is" : "CHANGED to", hx);
        n.session = id;
      }
    }
    if (cls != 0x20) return;
    ++data_frames;

    // ---- data-class events
    if (mt == 0x79) return;  // discovery broadcast every ~6 s: counted only
    if (!mt_name(mt) && seen_unknown_.insert_new(mt))
      ESP_LOGW(TAG, "[%s] NEW message type %02X from %02X to %02X len %u", wall.c_str(), mt, src, dst, plen);
    if (mt == 0xF9 || mt == 0x7A || mt == 0xFA || mt == 0x7B || mt == 0xFB) {
      char hx[64]; to_hex(p, plen < 19 ? plen : 19, hx, sizeof(hx));
      ESP_LOGI(TAG, "[%s] REGISTRATION %s%s %02X->%02X: %s", wall.c_str(), mt & 0x80 ? "reply " : "",
               mt_name(mt), src, dst, hx);
    }
    if ((mt == 0x03 || mt == 0x83) && plen >= 4) describe_control(src, dst, mt, p, plen);
    if (mt == 0x87) {
      char hx[32]; to_hex(p, plen < 8 ? plen : 8, hx, sizeof(hx));
      last_sensor_87 = std::string(wall) + " " + hx;
      if (f.d[6] == 0x05) { decode_outdoor(p, plen); if (!std::isnan(outdoor_f)) outdoor_us = f.last_us; }
    }
    if (mt == 0x82) decode_status(f.d[6], p, plen);
    // Control, outdoor temperature and status are logged decoded above; raw-track everything else.
    const bool decoded = (mt & 0x7F) == 0x03 || (mt == 0x87 && f.d[6] == 0x05) ||
                         (mt == 0x82 && (f.d[6] == 0x03 || f.d[6] == 0x05));
    if (!decoded) track_change(src, dst, f.d[6], mt, p, plen);
  }

  // Called from the ESPHome main loop.
  void service(int64_t now) {
    if (poll_pending_ && now - poll_end_us_ > POLL_TIMEOUT_US) {
      unanswered(nodes[poll_addr_], -1);
      poll_pending_ = false;
    }
    if (!next_summary_us_) next_summary_us_ = now + SUMMARY_US;
    if (now >= next_summary_us_) { summary(now); next_summary_us_ = now + SUMMARY_US; }
  }

  void summary(int64_t now) {
    ESP_LOGI(TAG, "[%s] SUMMARY frames=%lu data=%lu not_acked=%lu max_gap=%lums (window %lums) since_last=%lums",
             wall.c_str(), (unsigned long)frames, (unsigned long)data_frames, (unsigned long)not_acked,
             (unsigned long)max_gap_ms, (unsigned long)window_max_gap_ms,
             (unsigned long)(last_frame_us ? (now - last_frame_us) / 1000 : 0));
    window_max_gap_ms = 0;
    for (auto &kv : nodes) {
      Node &n = kv.second;
      if (!n.polls || (!n.replies && !n.window_reply.n)) continue;
      const Latency &w = n.window_reply;
      ESP_LOGI(TAG,
               "  %02X %-12s polls=%lu replies=%lu unanswered=%lu (max run %lu) poll_gap max=%lums window=%lums | "
               "reply turnaround window: n=%lu min=%lu.%01lu avg=%lu.%01lu max=%lu.%01lu ms | hist <5:%lu <10:%lu "
               "<20:%lu <50:%lu <100:%lu <200:%lu <300:%lu >=300:%lu",
               kv.first, node_name(kv.first), (unsigned long)n.polls, (unsigned long)n.replies,
               (unsigned long)n.unanswered, (unsigned long)n.max_consec, (unsigned long)n.max_poll_gap_ms,
               (unsigned long)n.window_max_poll_gap_ms, (unsigned long)w.n,
               (unsigned long)(w.n ? w.min_us / 1000 : 0), (unsigned long)(w.n ? w.min_us % 1000 / 100 : 0),
               (unsigned long)(w.avg_us() / 1000), (unsigned long)(w.avg_us() % 1000 / 100),
               (unsigned long)(w.max_us / 1000), (unsigned long)(w.max_us % 1000 / 100),
               (unsigned long)w.hist[0], (unsigned long)w.hist[1], (unsigned long)w.hist[2],
               (unsigned long)w.hist[3], (unsigned long)w.hist[4], (unsigned long)w.hist[5],
               (unsigned long)w.hist[6], (unsigned long)w.hist[7]);
      n.window_reply = Latency{};
      n.window_max_poll_gap_ms = 0;
    }
  }

  void mark(const std::string &note) {
    ++marks;
    ESP_LOGI(TAG, "==================== MARK #%lu [%s] %s ====================", (unsigned long)marks,
             wall.c_str(), note.c_str());
  }

  bool defrost_active() const { return defrost || defrost_hp_; }

  // Values for Home Assistant sensors.
  float node_value(uint8_t addr, int which, int64_t now) {
    auto it = nodes.find(addr);
    if (it == nodes.end()) return 0;
    const Node &n = it->second;
    switch (which) {
      case 0: return n.reply.n ? n.reply.last_us / 1000.0f : 0;
      case 1: return n.reply.n ? n.reply.max_us / 1000.0f : 0;
      case 2: return n.reply.n ? n.reply.avg_us() / 1000.0f : 0;
      case 3: return float(n.unanswered);
      case 4: return float(n.max_poll_gap_ms);
      case 5: return n.last_heard_us ? (now - n.last_heard_us) / 1e6f : 0;
      case 6: return float(n.polls);
      case 7: return n.reply.n ? n.reply.min_us / 1000.0f : 0;
      default: return 0;
    }
  }

 private:
  struct ByteSet {
    bool bits[256] = {};
    bool insert_new(uint8_t x) { if (bits[x]) return false; bits[x] = true; return true; }
  } seen_unknown_;
  std::map<uint32_t, std::vector<uint8_t>> last_payload_;
  bool poll_pending_ = false, ack_pending_ = false;
  uint8_t poll_addr_ = 0, ack_from_ = 0, ack_to_ = 0, ack_mt_ = 0;
  int64_t poll_end_us_ = 0, ack_end_us_ = 0, next_summary_us_ = 0;

  void unanswered(Node &n, int next_src) {
    n.unanswered++; n.consec_unanswered++;
    if (n.consec_unanswered > n.max_consec) n.max_consec = n.consec_unanswered;
    char reason[48];
    if (next_src < 0) snprintf(reason, sizeof(reason), "no frame at all within 1 s");
    else snprintf(reason, sizeof(reason), "next frame came from %02X", unsigned(next_src));
    if (n.replies == 0) {  // address that has never answered (coordinator probing empty slots)
      ESP_LOGD(TAG, "[%s] probe of empty address %02X unanswered (%s)", wall.c_str(), poll_addr_, reason);
      return;
    }
    ESP_LOGW(TAG, "[%s] POLL UNANSWERED: %02X (%s) run=%lu total=%lu (%s)", wall.c_str(), poll_addr_,
             node_name(poll_addr_), (unsigned long)n.consec_unanswered, (unsigned long)n.unanswered, reason);
  }

  static const char *fan_mode_name(uint8_t m) {
    static const char *const n[] = {"manual", "cool", "heat", "aux-heat", "emergency", "defrost"};
    return m < 6 ? n[m] : "mode?";
  }
  // Refresh timer byte: high nibble = minutes, low nibble = 1/16 minute (3.75 s).
  static void refresh_str(uint8_t r, char *out, size_t cap) {
    const unsigned ms = (r >> 4) * 60000u + (r & 15u) * 3750u;
    snprintf(out, cap, "%um%02u.%us", ms / 60000u, (ms / 1000u) % 60u, (ms / 100u) % 10u);
  }
  static float pct(uint8_t v) { return v / 2.0f; }  // 0-200 = 0-100 %, 0.5 % steps

  void describe_control(uint8_t src, uint8_t dst, uint8_t mt, const uint8_t *p, uint8_t plen) {
    const char *what;
    switch (p[0]) {
      case 0x62: what = "DEHUMIDIFY"; break;
      case 0x63: what = "HUMIDIFY"; break;
      case 0x64: what = "HEAT"; break;
      case 0x65: what = "COOL"; break;
      case 0x66: what = "FAN"; break;
      case 0x67: what = "BACKUP/EMERGENCY HEAT"; break;
      case 0x68: what = "DEFROST HEAT"; break;
      case 0x69: what = "AUX HEAT"; break;
      default: what = "control"; break;
    }
    char hx[64]; to_hex(p, plen < 16 ? plen : 16, hx, sizeof(hx));
    char rf[16]; refresh_str(p[2], rf, sizeof(rf));
    const bool reply = mt & 0x80;
    char detail[96];
    float demand;
    if (p[0] == 0x66 && plen >= 5) {
      demand = pct(p[4]);
      if (plen >= 6)
        snprintf(detail, sizeof(detail), "mode=%s %.1f%% rate=0x%02X", fan_mode_name(p[3]), demand, p[5]);
      else
        snprintf(detail, sizeof(detail), "mode=%s %.1f%%", fan_mode_name(p[3]), demand);
    } else {
      demand = pct(p[3]);
      snprintf(detail, sizeof(detail), "%.1f%%%s", demand,
               p[3] == 0 ? " (OFF)" : p[0] == 0x64 || p[0] == 0x65 ? (p[3] <= 0x3C ? " (stage 1)" : " (stage 2)") : "");
    }
    ESP_LOGI(TAG, "[%s] %s%s %s refresh=%s  %02X(%s)->%02X(%s)  [%s]", wall.c_str(), reply ? "reply: " : "", what,
             detail, rf, src, node_name(src), dst, node_name(dst), hx);
    if (!reply && src == 0x01) {
      char buf[120];
      snprintf(buf, sizeof(buf), "%s %s %s", wall.c_str(), what, detail);
      last_command = buf;
      if (p[0] == 0x62) stat_dehum_pct = demand;
      if (p[0] == 0x64 || p[0] == 0x65 || p[0] == 0x67) {
        stat_demand_pct = demand;
        stat_mode = demand > 0 ? (p[0] == 0x64 ? "heat" : p[0] == 0x65 ? "cool" : "emergency heat") : "idle";
      }
    }
  }

  // 0x87 sensor reply: 00 02 <lo> <hi>. Bit 15 valid, bit 14 negative, bits 13-4 whole, bits 3-0 sixteenths.
  void decode_outdoor(const uint8_t *p, uint8_t plen) {
    if (plen < 4 || p[0] != 0x00 || p[1] < 2) return;
    const uint16_t v = uint16_t(p[2] | (p[3] << 8));
    if (!(v & 0x8000)) return;
    float t = float((v >> 4) & 0x3FF) + (v & 0x0F) / 16.0f;
    if (v & 0x4000) t = -t;
    if (std::isnan(outdoor_f) || std::fabs(t - outdoor_f) >= 0.5f)
      ESP_LOGI(TAG, "[%s] OUTDOOR %.1f F", wall.c_str(), t);
    outdoor_f = t;
  }

  void edge(const char *name, bool now_on, bool &state, float value) {
    if (now_on == state) return;
    state = now_on;
    if (now_on) {
      flag_since_[name] = last_frame_us;
      ESP_LOGW(TAG, "[%s] ***** %s STARTED (%.1f%%) *****", wall.c_str(), name, value);
    } else {
      const int64_t d = last_frame_us - flag_since_[name];
      ESP_LOGW(TAG, "[%s] ***** %s ENDED after %lu s *****", wall.c_str(), name, (unsigned long)(d / 1000000));
    }
  }

  // 0x82 status replies. Layouts: kdschlosser/ClimateTalk MDI decoders (MIT), checked against our captures.
  void decode_status(uint8_t nt, const uint8_t *p, uint8_t plen) {
    if (plen < 4 || p[0] != 0x00) return;
    const uint8_t *d = p + 2;
    const uint8_t n = uint8_t(plen - 2);
    char line[220];
    if (nt == 0x03 && n >= 20) {  // air handler
      const float cfm = float(d[12] | (d[13] << 8));
      snprintf(line, sizeof(line),
               "AIR HANDLER: fan %s demand %.1f%% actual %.1f%% %.0f CFM | heat %.1f%% defrost %.1f%% "
               "emergency %.1f%% aux %.1f%% | humid %.1f%% dehum %.1f%% | faults %02X/%02X",
               fan_mode_name(d[3]), pct(d[4]), pct(d[15]), cfm, pct(d[2]), pct(d[7]), pct(d[8]), pct(d[9]),
               pct(d[10]), pct(d[11]), d[0], d[1]);
      if (line != last_ah_line_) { ESP_LOGI(TAG, "[%s] %s", wall.c_str(), line); last_ah_line_ = line; }
      ah_cfm = cfm; ah_fan_pct = pct(d[15]); ah_fan_mode = fan_mode_name(d[3]);
      ah_fault_crit = d[0]; ah_fault_minor = d[1];
      ah_dehum_pct = pct(d[11]); ah_dehum_actual = pct(d[19]);
      edge("DEFROST (air handler)", d[7] > 0, defrost, pct(d[7]));
      edge("EMERGENCY HEAT (air handler)", d[8] > 0, emergency_heat, pct(d[8]));
      edge("AUX HEAT STRIPS (air handler)", d[9] > 0, aux_heat, pct(d[9]));
      if ((d[0] || d[1]) && !ah_fault_logged_) {
        ESP_LOGW(TAG, "[%s] AIR HANDLER FAULT critical=%02X minor=%02X", wall.c_str(), d[0], d[1]);
        ah_fault_logged_ = true;
      }
      if (!d[0] && !d[1]) ah_fault_logged_ = false;
    } else if (nt == 0x05 && n >= 12) {  // heat pump
      snprintf(line, sizeof(line),
               "HEAT PUMP: heat %.1f%% (actual %.1f%%) cool %.1f%% (actual %.1f%%) defrost %.1f%% fan %.1f%% "
               "dehum %.1f%% | faults %02X/%02X",
               pct(d[2]), pct(d[5]), pct(d[3]), pct(d[6]), pct(d[7]), pct(d[8]), pct(d[4]), d[0], d[1]);
      if (line != last_hp_line_) { ESP_LOGI(TAG, "[%s] %s", wall.c_str(), line); last_hp_line_ = line; }
      hp_heat_actual = pct(d[5]); hp_cool_actual = pct(d[6]); this->hp_defrost = d[7] > 0;
      hp_fault_crit = d[0]; hp_fault_minor = d[1];
      hp_dehum_pct = pct(d[4]); hp_dehum_actual = pct(d[11]);
      bool hp_defrost = defrost_hp_;
      edge("DEFROST (heat pump)", d[7] > 0, hp_defrost, pct(d[7]));
      defrost_hp_ = hp_defrost;
      if ((d[0] || d[1]) && !hp_fault_logged_) {
        ESP_LOGW(TAG, "[%s] HEAT PUMP FAULT critical=%02X minor=%02X", wall.c_str(), d[0], d[1]);
        hp_fault_logged_ = true;
      }
      if (!d[0] && !d[1]) hp_fault_logged_ = false;
    }
  }

  std::map<std::string, int64_t> flag_since_;
  std::string last_ah_line_, last_hp_line_;
  bool defrost_hp_ = false, ah_fault_logged_ = false, hp_fault_logged_ = false;

  void track_change(uint8_t src, uint8_t dst, uint8_t nt, uint8_t mt, const uint8_t *p, uint8_t plen) {
    // nt (header byte 6) = type of the node that originated the data, so relayed
    // heat-pump status and air-handler status are tracked separately.
    const uint32_t key = (uint32_t(src) << 24) | (uint32_t(dst) << 16) | (uint32_t(nt) << 8) | mt;
    std::vector<uint8_t> now(p, p + plen);
    auto it = last_payload_.find(key);
    if (it != last_payload_.end() && it->second == now) return;
    char hx[MAX_FRAME * 3 + 4];
    to_hex(p, plen < 48 ? plen : 48, hx, sizeof(hx));
    if (it == last_payload_.end()) {
      ESP_LOGI(TAG, "[%s] first %s %02X->%02X (from type %02X) len=%u: %s%s", wall.c_str(), mt_name(mt) ? mt_name(mt) : "?",
               src, dst, nt, plen, hx, plen > 48 ? " ..." : "");
    } else {
      char idx[160]; size_t at = 0; idx[0] = 0;
      const size_t n = plen > it->second.size() ? plen : it->second.size();
      for (size_t i = 0; i < n && at + 6 < sizeof(idx); ++i) {
        const int a = i < it->second.size() ? it->second[i] : -1, b = i < plen ? p[i] : -1;
        if (a != b) at += snprintf(idx + at, sizeof(idx) - at, "%s%u", at ? "," : "", unsigned(i));
      }
      ESP_LOGI(TAG, "[%s] CHANGED %s %02X->%02X (from type %02X) len=%u bytes[%s]: %s%s", wall.c_str(),
               mt_name(mt) ? mt_name(mt) : "?", src, dst, nt, plen, idx, hx, plen > 48 ? " ..." : "");
    }
    last_payload_[key] = now;
  }

};

// ------------------------------------------------------------------ globals
inline Decoder &decoder() { static Decoder d; return d; }
inline Monitor &monitor() { static Monitor m; return m; }

#ifndef CN_NATIVE_TEST
constexpr uart_port_t PORT = UART_NUM_2;
inline QueueHandle_t &queue() { static QueueHandle_t q = nullptr; return q; }
inline volatile uint32_t &queue_overflow() { static volatile uint32_t n = 0; return n; }
inline bool &started() { static bool s = false; return s; }

inline void reader_task(void *) {
  uint8_t buf[129];
  for (;;) {
    // Block until one byte arrives (wakes as soon as the RX interrupt stores it).
    int n = uart_read_bytes(PORT, buf, 1, pdMS_TO_TICKS(20));
    const int64_t now = esp_timer_get_time();
    Decoder &dec = decoder();
    if (n <= 0) {
      if (dec.pending() && now - dec.last_ts() > PARTIAL_RESET_US) dec.reset_partial();
      continue;
    }
    size_t more = 0;
    uart_get_buffered_data_len(PORT, &more);
    if (more > sizeof(buf) - 1) more = sizeof(buf) - 1;
    if (more) { int m = uart_read_bytes(PORT, buf + 1, more, 0); if (m > 0) n += m; }
    // Bytes read together arrived back-to-back; the last one arrived at 'now'.
    for (int i = 0; i < n; ++i) {
      const int64_t ts = now - int64_t(n - 1 - i) * BYTE_US;
      dec.feed(buf[i], ts, [](const Frame &f) {
        if (xQueueSend(queue(), &f, 0) != pdTRUE) queue_overflow() = queue_overflow() + 1;
      });
    }
  }
}

// Call once from on_boot.
inline void start() {
  if (started()) return;
  uart_config_t c;
  memset(&c, 0, sizeof(c));
  c.baud_rate = 9600;
  c.data_bits = UART_DATA_8_BITS;
  c.parity = UART_PARITY_DISABLE;
  c.stop_bits = UART_STOP_BITS_1;
  c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  c.source_clk = UART_SCLK_DEFAULT;
  esp_err_t e1 = uart_param_config(PORT, &c);
  // TX, RTS, CTS: not connected. Only GPIO16 is routed (RX).
  esp_err_t e2 = uart_set_pin(PORT, UART_PIN_NO_CHANGE, RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  // 4 KB RX ring buffer, NO TX buffer, no event queue.
  esp_err_t e3 = uart_driver_install(PORT, 4096, 0, 0, nullptr, 0);
  uart_set_rx_full_threshold(PORT, 1);  // interrupt on every byte -> accurate timestamps
  uart_set_rx_timeout(PORT, 2);
  queue() = xQueueCreate(48, sizeof(Frame));
  if (e1 != ESP_OK || e2 != ESP_OK || e3 != ESP_OK || !queue()) {
    ESP_LOGE(TAG, "UART start failed (param=%d pin=%d install=%d queue=%p)", e1, e2, e3, (void *)queue());
    return;
  }
  xTaskCreatePinnedToCore(reader_task, "cn_rx", 4096, nullptr, 10, nullptr, 1);
  started() = true;
  ESP_LOGI(TAG, "ComfortNet RX-only monitor on UART2 RX=GPIO%d 9600 8N1. TX not configured; nothing is ever sent.",
           RX_GPIO);
}

// Call every loop pass (interval: 20ms). Drains frames and runs timers.
inline void service(const std::string &wall, bool log_all) {
  if (!started()) return;
  Monitor &m = monitor();
  m.wall = wall; m.log_all = log_all;
  Frame f;
  int budget = 32;
  while (budget-- > 0 && xQueueReceive(queue(), &f, 0) == pdTRUE) {
    m.on_frame(f);
  }
  static uint32_t reported_overflow = 0;
  if (queue_overflow() != reported_overflow) {
    ESP_LOGW(TAG, "frame queue overflowed: %lu frames lost (main loop stalled)", (unsigned long)queue_overflow());
    reported_overflow = queue_overflow();
  }
  m.service(esp_timer_get_time());
}

inline float uptime_s() { return esp_timer_get_time() / 1e6f; }
inline float node_value(uint8_t addr, int which) { return monitor().node_value(addr, which, esp_timer_get_time()); }
// Seconds since the last outdoor-temperature reading from the heat pump (NAN = none yet).
inline float outdoor_age_s() {
  const int64_t t = monitor().outdoor_us;
  return t ? (esp_timer_get_time() - t) / 1e6f : NAN;
}
inline float bus_silence_s() {
  const int64_t t = monitor().last_frame_us;
  return t ? (esp_timer_get_time() - t) / 1e6f : 0;
}
#endif

}  // namespace cn
