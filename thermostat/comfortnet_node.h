#pragma once
// ComfortNet / ClimateTalk THERMOSTAT NODE for ESPHome (ESP-IDF)  - control-v1
//
// Joins the Goodman ComfortNet bus as a thermostat (node type 0x01) and keeps
// the link alive exactly the way the CTK02AA does in our bus captures:
//   * answers the coordinator's Node Discovery (after a random slot delay),
//     the Set Address message, Get Node ID (0x7B), Node List (0x14),
//     message 0x05, and the shared-data sector (0x7D);
//   * ACKs every poll and every data frame ~105 ms after the frame ends
//     (the air handler and heat pump reply at 104.8 ms);
//   * holds its own replies until the coordinator polls it, then sends one;
//   * optionally asks for read-only data (outdoor temperature 0x07, status
//     0x02) the same way the CTK02 does, so Home Assistant gets live values;
//   * rejoins if the coordinator stops polling it for 30 s or starts
//     searching for a thermostat again (coordinator reboot).
//
// CONTROL (new in control-v1): heat / cool / fan / backup-heat / dehumidify
// demands are sent exactly as the CTK02 sends them (captured 11/16-11/17):
//   heat   FF<-01 hdr 01 64 00  payload 64 00 60 <demand>
//   cool   FF<-01 hdr 01 65 00  payload 65 00 60 <demand>
//   backup FF<-01 hdr 01 67 00  payload 67 00 60 <demand>
//   fan    FF<-01 hdr 01 66 00  payload 66 00 60 00 <demand>   (manual fan)
//   dehum  FF<-01 hdr 02 05 00  payload 62 00 60 <demand>
// 0x60 = 6-minute refresh timeout; we re-send every 5 minutes like the CTK02,
// so if this ESP32 dies the equipment drops the call within 6 minutes.
// Every outgoing frame still passes an allow-list (allowed_out()): a control
// frame must match the table above exactly, its demand must be <= 100 %, and
// a non-zero demand is only allowed while "Control enabled" is on. Sending a
// demand of 0 (stop) is always allowed.
//
// Needs comfortnet_monitor.h (sniffer v3) in the same folder: its decoder,
// frame logger and plain-English decoding are reused for diagnostics.
#include "comfortnet_monitor.h"

#include <cctype>
#include <cstdarg>
#include <cstdlib>
#include <atomic>
#include <deque>

#ifndef CN_NATIVE_TEST
#include "esp_random.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#endif

namespace ctn {

using cn::BYTE_US;
using cn::Frame;
using cn::MAX_FRAME;

static const char *const TAG = "node";

constexpr uint8_t NODE_TYPE = 0x01;   // thermostat
constexpr uint8_t COORD = 0xFF;       // air handler address
constexpr int64_t MS = 1000;

struct Config {
  int64_t reply_delay_us = 105 * MS;      // after the last byte of the frame we answer
  int64_t rejoin_after_us = 30000 * MS;   // no poll for this long -> give up address
  int64_t set_address_wait_us = 5000 * MS;
  int64_t slot_min_us = 150 * MS, slot_max_us = 1200 * MS;  // spec allows 100-2500 ms
  int64_t first_request_us = 15000 * MS;  // after joining
  int64_t request_every_us = 20000 * MS;  // CTK02 asks the heat pump every ~20 s
  int64_t request_timeout_us = 5000 * MS;
  int max_resends = 3;
  int64_t refresh_every_us = 300000 * MS;  // CTK02 re-sends every 300 s (timeout byte 0x60 = 6 min)
  int64_t step_gap_us = 3000 * MS;         // CTK02 steps 78 -> 3C -> 00 about 3 s apart
  int64_t first_control_us = 10000 * MS;   // after joining, wait for the join sequence before any demand
};

struct Out {
  uint16_t len = 0;
  uint8_t d[MAX_FRAME] = {};
  const char *why = "";
  uint8_t step_from = 0;   // control frames only: the demand this frame steps DOWN from (0 = not a step-down)
};

// Builds a frame and appends the two check bytes (0 is sent as 0xFF, as the
// Goodman equipment does - verified against 37 289 captured frames).
inline uint16_t build(Out &o, uint8_t dst, uint8_t src, uint8_t subnet, uint8_t b3, uint8_t b4, uint8_t b5,
                      uint8_t mt, uint8_t cls, const uint8_t *p, uint8_t n, const char *why) {
  uint8_t *d = o.d;
  d[0] = dst; d[1] = src; d[2] = subnet; d[3] = b3; d[4] = b4; d[5] = b5;
  d[6] = NODE_TYPE; d[7] = mt; d[8] = cls; d[9] = n;
  if (n) memcpy(d + 10, p, n);
  unsigned a = 0xAA, b = 0;
  for (size_t i = 0; i < 10u + n; ++i) { a = (a + d[i]) % 255u; b = (b + a) % 255u; }
  const unsigned a1 = (255u - b) % 255u;
  unsigned x = (a1 + 255u - a) % 255u, y = (255u - a1) % 255u;
  d[10 + n] = uint8_t(x ? x : 255); d[11 + n] = uint8_t(y ? y : 255);
  o.len = uint16_t(12 + n); o.why = why;
  return o.len;
}

// Outgoing allow-list. ACKs (class A0) are always allowed. Data frames only for
// the join/maintenance replies and three read-only requests.
// Control channels, in the CTK02's exact format.
enum Ch { CH_HEAT = 0, CH_COOL, CH_FAN, CH_BACKUP, CH_DEHUM, CH_COUNT };
struct ChanDef { uint8_t cmd, b3, b4; bool fan; const char *name; };
static const ChanDef CHANS[CH_COUNT] = {
    {0x64, 0x01, 0x64, false, "HEAT"},   {0x65, 0x01, 0x65, false, "COOL"},
    {0x66, 0x01, 0x66, true, "FAN"},     {0x67, 0x01, 0x67, false, "BACKUP HEAT"},
    {0x62, 0x02, 0x05, false, "DEHUMIDIFY"}};
constexpr uint8_t MAX_DEMAND = 0xC8;  // 100 %

inline int chan_of_cmd(uint8_t cmd) {
  for (int i = 0; i < CH_COUNT; ++i) if (CHANS[i].cmd == cmd) return i;
  return -1;
}
// Demand byte of a control frame, or -1 if the frame is not a well-formed control frame.
inline int control_demand(const Out &o) {
  if (o.d[7] != 0x03 || o.d[8] != 0x20) return -1;
  const uint8_t n = o.d[9];
  const uint8_t *p = o.d + 10;
  const int ch = chan_of_cmd(n ? p[0] : 0);
  if (ch < 0) return -1;
  const ChanDef &c = CHANS[ch];
  if (o.d[0] != 0xFF || o.d[3] != c.b3 || o.d[4] != c.b4 || o.d[5] != 0x00) return -1;
  if (n != (c.fan ? 5 : 4) || p[1] != 0x00 || p[2] != 0x60) return -1;
  if (c.fan && p[3] != 0x00) return -1;  // manual fan mode only
  const uint8_t dem = c.fan ? p[4] : p[3];
  return dem <= MAX_DEMAND ? dem : -1;
}

// Outgoing allow-list. ACKs (class A0) are always allowed. Data frames only for
// the join/maintenance replies, three read-only requests and well-formed control
// frames (non-zero demand only when control_on).
inline bool allowed_out(const Out &o, bool control_on = false) {
  const uint8_t mt = o.d[7], cls = o.d[8];
  if (cls == 0xA0) return true;
  if (cls != 0x20) return false;
  switch (mt) {
    case 0xF9: case 0xFA: case 0xFB: case 0x94: case 0x85: case 0xFD:  // replies the CTK02 sends
    case 0x01: case 0x02: case 0x07:                                    // get-config / get-status / get-sensor
      return true;
    case 0x03: {
      const int dem = control_demand(o);
      // 0 is always allowed. With control OFF the only non-zero frame allowed is a step-down
      // to stage 1 (78 -> 3C on the way to 00), never an increase.
      return dem == 0 || (dem > 0 && control_on) ||
             (dem > 0 && dem <= 0x3C && o.step_from > dem);
    }
    default:
      return false;
  }
}

enum class State { UNADDRESSED, WAIT_SET_ADDRESS, ADDRESSED };
inline const char *state_name(State s) {
  return s == State::ADDRESSED ? "joined" : s == State::WAIT_SET_ADDRESS ? "waiting for address" : "not joined";
}

struct Stats {
  uint32_t polls = 0, poll_replies = 0, data_rx = 0, acks_sent = 0, responses_sent = 0, responses_acked = 0,
           resends = 0, dropped_responses = 0, joins = 0, drops = 0, echoes = 0, busy_skips = 0, blocked = 0,
           unhandled = 0, naks = 0, discovery_replies = 0, requests_sent = 0, request_replies = 0,
           request_timeouts = 0, late_tx = 0, duplicate_requests = 0,
           ctrl_changes = 0, ctrl_refreshes = 0, ctrl_confirmed = 0, ctrl_lost = 0, interlocks = 0;
  cn::Latency reply;        // end of received frame -> start of our transmission
  int64_t last_poll_us = 0;
};

class Node {
 public:
  Config cfg;
  Stats st;
  uint8_t mac[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  volatile bool enabled = true;           // OFF = completely silent on the bus
  volatile bool requests_enabled = true;  // read-only 0x07/0x02 requests
  volatile bool rejoin_request = false;   // set from the main loop; handled in tick()
  std::atomic<bool> control_enabled{false};  // master switch for non-zero demands
  std::atomic<uint8_t> want[CH_COUNT];       // demands requested by the thermostat logic (main loop)
  uint8_t sent_demand[CH_COUNT] = {};        // last demand put on the bus (node task)
  uint8_t confirmed[CH_COUNT] = {};          // last demand echoed back by the equipment (0x83)
  Node() { for (auto &w : want) w.store(0); }
  void set_demand(int ch, uint8_t v) {
    if (ch >= 0 && ch < CH_COUNT) want[ch].store(v > MAX_DEMAND ? MAX_DEMAND : v);
  }
  void (*event_fn)(char level, const char *msg) = nullptr;
  uint32_t (*rand_fn)() = nullptr;

  State state = State::UNADDRESSED;
  uint8_t addr = 0, subnet = 0;
  uint8_t session[8] = {};
  uint8_t coord_id[14] = {};
  bool have_coord = false;
  int64_t joined_us = 0;

  void begin(int64_t now) {
    new_session();
    state = State::UNADDRESSED;
    ev('I', "thermostat node ready, MAC %s, waiting for the air handler's discovery broadcast", hex(mac, 8).c_str());
    (void)now;
  }

  // ---- called by the UART reader for every received byte (bus activity)
  void on_byte(int64_t now) { last_rx_byte_us_ = now; if (slot_armed_) slot_traffic_ = true; }

  // ---- called for every complete, checksum-valid frame. Returns true if it was our own echo.
  bool on_frame(const Frame &f, int64_t now) {
    if (last_tx_.len && f.len == last_tx_.len && memcmp(f.d, last_tx_.d, f.len) == 0 &&
        now - last_tx_start_us_ < int64_t(f.len) * BYTE_US + 80 * MS) {
      ++st.echoes; last_tx_.len = 0;
      if (!echo_reported_) { echo_reported_ = true; ev('I', "RS-485 module echoes our own transmissions (handled)"); }
      return true;
    }
    if (!enabled) return false;
    const uint8_t dst = f.d[0], src = f.d[1], sub = f.d[2], mt = f.d[7], cls = f.d[8], n = f.d[9];
    const uint8_t *p = f.d + 10;
    const int64_t end = f.last_us;
    if (src != COORD) return false;  // only the coordinator talks to thermostats

    // ---------------- broadcasts on subnet 0 (discovery, set address)
    if (dst == 0x00 && sub == 0x00) {
      if (mt == 0x79 && cls == 0x20) on_discovery(n ? p[0] : 0, end);
      else if (mt == 0x7A && cls == 0x20) on_set_address(p, n, end);
      else if (mt == 0x76) { if (!conf_reported_) { conf_reported_ = true; ev('I', "address confirmation broadcast seen"); } }
      return false;
    }
    if (state != State::ADDRESSED || dst != addr || sub != subnet) return false;

    // ---------------- poll (R2R): A0, message type 0, payload starts 00
    if (cls == 0xA0 && mt == 0x00 && n >= 1 && p[0] == 0x00) {
      ++st.polls; st.last_poll_us = end;
      if (n >= 17) remember_coord(p + 3);
      if (awaiting_ack_) {  // our last data frame was never ACKed
        awaiting_ack_ = false;
        if (++tries_ > cfg.max_resends) {
          ++st.dropped_responses;
          ev('W', "giving up on reply %02X after %d tries", outbox_.front().d[7], tries_);
          ctrl_lost(outbox_.front());
          outbox_.pop_front(); tries_ = 0;
        } else {
          ++st.resends;
        }
      }
      // Never let a frame the allow-list would refuse sit at the head of the outbox:
      // drop it here so this poll is still answered (a blocked head used to cost polls and a rejoin).
      while (!outbox_.empty() && !allowed_out(outbox_.front(), control_enabled.load())) {
        ++st.blocked; tries_ = 0;
        ev('E', "BLOCKED outgoing message %02X (not on allow-list) - dropped", outbox_.front().d[7]);
        ctrl_lost(outbox_.front());
        outbox_.pop_front();
      }
      if (!outbox_.empty()) {
        Out o = outbox_.front();
        awaiting_ack_ = true; awaiting_mt_ = o.d[7];
        schedule(o, end);
        ++st.responses_sent;
      } else {
        schedule_ack(0x00, 0x00, 0x00, 0x00, end, "poll ack");
      }
      ++st.poll_replies;
      return false;
    }

    // ---------------- ACK from coordinator for our data frame
    if (cls == 0xA0) {
      if (awaiting_ack_ && mt == awaiting_mt_) {
        awaiting_ack_ = false; tries_ = 0;
        if (n >= 1 && p[0] != 0x06) {
          ++st.naks; ev('W', "coordinator answered our %02X with %02X (not ACK)", mt, p[0]);
          if (!outbox_.empty()) ctrl_lost(outbox_.front());
        } else ++st.responses_acked;
        if (!outbox_.empty()) outbox_.pop_front();
      }
      return false;
    }

    // ---------------- data frame addressed to us: ACK it, then queue the reply
    if (cls != 0x20) return false;
    ++st.data_rx;
    schedule_ack(f.d[3], f.d[4], f.d[5], mt, end, "data ack");
    Out r;
    switch (mt) {
      case 0x7B: {  // get node ID -> 01 + MAC + session
        uint8_t q[17]; q[0] = NODE_TYPE; memcpy(q + 1, mac, 8); memcpy(q + 9, session, 8);
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0xFB, 0x20, q, 17, "node id");
        queue_reply(r);
        break;
      }
      case 0x14:  // node list -> echo
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0x94, 0x20, p, n, "node list echo");
        queue_reply(r);
        break;
      case 0x05: {  // CTK02 always answers AC 06
        static const uint8_t q[2] = {0xAC, 0x06};
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0x85, 0x20, q, 2, "0x05 reply");
        queue_reply(r);
        break;
      }
      case 0x7D:  // shared-data sector -> echo
        build(r, COORD, addr, subnet, f.d[3], f.d[4], f.d[5], 0xFD, 0x20, p, n, "sector echo");
        queue_reply(r);
        break;
      case 0x81: case 0x82: case 0x87:  // replies to our read-only requests
        if (req_pending_ && (mt & 0x7F) == req_mt_) { req_pending_ = false; ++st.request_replies; }
        break;
      case 0x83: {  // equipment echoing a control demand back (relayed by the air handler)
        const int ch = chan_of_cmd(n ? p[0] : 0);
        if (ch >= 0 && n >= 4) {
          confirmed[ch] = CHANS[ch].fan ? (n >= 5 ? p[4] : 0) : p[3];
          ++st.ctrl_confirmed;
        }
        break;
      }
      default:
        ++st.unhandled;
        ev('W', "message %02X (%u bytes) from coordinator: ACKed, no reply known", mt, n);
        break;
    }
    return false;
  }

  // ---- timers. Call often (every loop of the reader task).
  void tick(int64_t now) {
    if (rejoin_request) { rejoin_request = false; drop(now, "rejoin requested"); }
    if (!enabled) { tx_pending_ = false; slot_armed_ = false; return; }
    if (slot_armed_ && now >= slot_due_) {
      slot_armed_ = false;
      if (slot_traffic_) {
        ev('D', "traffic during slot delay; waiting for next discovery");
      } else {
        uint8_t q[18]; q[0] = NODE_TYPE; q[1] = 0x00; memcpy(q + 2, mac, 8); memcpy(q + 10, session, 8);
        Out o; build(o, COORD, 0x00, 0x00, 0, 0, 0, 0xF9, 0x20, q, 18, "discovery reply");
        schedule(o, now - cfg.reply_delay_us);  // send now
        state = State::WAIT_SET_ADDRESS; wait_since_ = now; ++st.discovery_replies;
        ev('I', "answered discovery, waiting for an address");
      }
    }
    if (state == State::WAIT_SET_ADDRESS && now - wait_since_ > cfg.set_address_wait_us) {
      state = State::UNADDRESSED;
      ev('W', "no Set Address after discovery reply; will answer the next discovery");
    }
    if (state == State::ADDRESSED && now - st.last_poll_us > cfg.rejoin_after_us) {
      drop(now, "not polled for 30 s");
    }
    // read-only requests, one at a time, never while a reply is waiting
    if (state == State::ADDRESSED) {
      control_tick(now);
      if (req_pending_ && req_sent_us_ != INT64_MAX && now - req_sent_us_ > cfg.request_timeout_us) {
        req_pending_ = false; ++st.request_timeouts;
        ev('W', "no answer to read-only request %02X", req_mt_);
      }
      if (requests_enabled && !req_pending_ && outbox_.empty() && now >= next_req_us_) {
        static const uint8_t mts[3] = {0x07, 0x02, 0x02}, tgt[3] = {0x05, 0x03, 0x05};
        const int i = req_idx_++ % 3;
        Out o; build(o, COORD, addr, subnet, 0x02, tgt[i], 0x00, mts[i], 0x20, nullptr, 0,
                     i == 0 ? "ask heat pump sensors" : i == 1 ? "ask air handler status" : "ask heat pump status");
        queue_reply(o);
        req_pending_ = true; req_mt_ = mts[i]; req_sent_us_ = INT64_MAX; ++st.requests_sent;  // timer starts when sent
        next_req_us_ = now + (i == 2 ? cfg.request_every_us : 1500 * MS);
      }
    }
  }

  // Next time tick()/take_tx() needs to run (for the reader's wait).
  int64_t next_deadline() const {
    int64_t t = INT64_MAX;
    if (tx_pending_) t = tx_due_;
    if (slot_armed_ && slot_due_ < t) t = slot_due_;
    return t;
  }

  // If a transmission is due, copy it out and return true. 'bus_busy' = bytes are
  // arriving right now; we then wait (up to 300 ms) rather than collide.
  bool take_tx(int64_t now, bool bus_busy, Out &out) {
    if (!tx_pending_ || now < tx_due_) return false;
    if (bus_busy) {
      if (now - tx_due_ > 300 * MS) {
        tx_pending_ = false; ++st.busy_skips;
        ev('W', "bus busy, skipped %s", tx_.why);
      }
      return false;
    }
    tx_pending_ = false;
    if (!allowed_out(tx_, control_enabled.load())) {  // belt and braces: nothing outside the allow-list leaves
      ++st.blocked;
      ev('E', "BLOCKED outgoing message %02X (not on allow-list)", tx_.d[7]);
      if (awaiting_ack_ && !outbox_.empty() && outbox_.front().len == tx_.len &&
          memcmp(outbox_.front().d, tx_.d, tx_.len) == 0) {   // don't retry it on every poll
        ctrl_lost(outbox_.front()); outbox_.pop_front(); awaiting_ack_ = false; tries_ = 0;
      }
      return false;
    }
    out = tx_;
    return true;
  }

  // Tell the node a frame actually went out at 'start' (start of first byte).
  void tx_started(const Out &o, int64_t start) {
    last_tx_ = o; last_tx_start_us_ = start;
    if (o.d[8] == 0xA0) ++st.acks_sent;
    const int64_t lat = start - tx_ref_us_;
    if (lat >= 0) st.reply.add(lat);
    if (lat > cfg.reply_delay_us + 60 * MS) ++st.late_tx;
    if (o.d[7] == 0xFA) finish_join(start);
    if (req_pending_ && req_sent_us_ == INT64_MAX && o.d[8] == 0x20 && o.d[7] == req_mt_) req_sent_us_ = start;
  }

  // Bring a node to a clean, unjoined state (also used by the "rejoin" button).
  void drop(int64_t now, const char *why) {
    if (state == State::ADDRESSED) ++st.drops;
    ev('W', "leaving the network: %s", why);
    state = State::UNADDRESSED; addr = 0; subnet = 0;
    outbox_.clear(); awaiting_ack_ = false; tries_ = 0; req_pending_ = false; tx_pending_ = false;
    new_session();
    (void)now;
  }

  size_t outbox_size() const { return outbox_.size(); }

 private:
  std::deque<Out> outbox_;
  bool awaiting_ack_ = false; uint8_t awaiting_mt_ = 0; int tries_ = 0;
  bool tx_pending_ = false; int64_t tx_due_ = 0, tx_ref_us_ = 0; Out tx_;
  Out last_tx_; int64_t last_tx_start_us_ = 0;
  int64_t last_rx_byte_us_ = 0;
  bool slot_armed_ = false, slot_traffic_ = false; int64_t slot_due_ = 0;
  int64_t wait_since_ = 0;
  bool pending_join_ = false; uint8_t join_addr_ = 0, join_subnet_ = 0;
  bool req_pending_ = false; uint8_t req_mt_ = 0; int64_t req_sent_us_ = 0, next_req_us_ = 0; uint32_t req_idx_ = 0;
  bool echo_reported_ = false, conf_reported_ = false;
  int64_t ch_last_us_[CH_COUNT] = {};
  bool ch_ever_[CH_COUNT] = {}, ch_unknown_[CH_COUNT] = {};
  bool interlock_active_ = false;

  // A control frame was dropped or refused: forget what we think the equipment has,
  // so the next control_tick() sends the demand again.
  void ctrl_lost(const Out &o) {
    if (o.d[7] != 0x03 || o.d[8] != 0x20) return;
    const int ch = chan_of_cmd(o.d[10]);
    if (ch < 0) return;
    ch_unknown_[ch] = true; ++st.ctrl_lost;
    ev('W', "%s demand frame not delivered; will send it again", CHANS[ch].name);
  }
  bool ctrl_in_flight(uint8_t cmd) const {
    for (const Out &q : outbox_) if (q.d[7] == 0x03 && q.d[10] == cmd) return true;
    return false;
  }
  // Decide which demands to put on the bus (runs in the node task while joined).
  void control_tick(int64_t now) {
    if (now - joined_us < cfg.first_control_us) return;  // let the join sequence finish first, like the CTK02
    const bool en = control_enabled.load();
    uint8_t tgt[CH_COUNT];
    for (int i = 0; i < CH_COUNT; ++i) tgt[i] = en ? want[i].load() : 0;
    if ((tgt[CH_HEAT] || tgt[CH_BACKUP]) && tgt[CH_COOL]) {  // never heat and cool at once
      tgt[CH_HEAT] = tgt[CH_BACKUP] = tgt[CH_COOL] = 0;
      if (!interlock_active_) { ++st.interlocks; ev('E', "heat and cool requested together: both forced OFF"); }
      interlock_active_ = true;
    } else {
      interlock_active_ = false;
    }
    for (int i = 0; i < CH_COUNT; ++i) {
      const ChanDef &c = CHANS[i];
      uint8_t t = tgt[i];
      const uint8_t s = sent_demand[i];
      // step down through stage 1 on the way to off, like the CTK02 (78 -> 3C -> 00)
      if (t == 0 && s > 0x3C && !ch_unknown_[i] && (i == CH_HEAT || i == CH_COOL || i == CH_BACKUP)) t = 0x3C;
      // heat pump <-> emergency heat handover: the new one starts only after the old one is fully off
      if (s == 0 && t > 0 && ((i == CH_HEAT && sent_demand[CH_BACKUP] > 0) || (i == CH_BACKUP && sent_demand[CH_HEAT] > 0)))
        t = 0;
      const bool first = en && !ch_ever_[i] && (i == CH_FAN || i == CH_DEHUM);  // CTK02 sends these at 0 after joining
      const bool change = t != s || ch_unknown_[i] || first;
      const bool refresh = !change && s > 0 && now - ch_last_us_[i] >= cfg.refresh_every_us;
      if (!change && !refresh) continue;
      if (change && ch_ever_[i] && !ch_unknown_[i] && now - ch_last_us_[i] < cfg.step_gap_us) continue;
      if (ctrl_in_flight(c.cmd) || outbox_.size() >= 4) continue;
      uint8_t q[5] = {c.cmd, 0x00, 0x60, 0x00, 0x00};
      uint8_t n = 4;
      if (c.fan) { q[3] = 0x00; q[4] = t; n = 5; } else { q[3] = t; }
      Out o; build(o, COORD, addr, subnet, c.b3, c.b4, 0x00, 0x03, 0x20, q, n, c.name);
      if (!ch_unknown_[i] && t < s) o.step_from = s;
      outbox_.push_back(o);
      sent_demand[i] = t; ch_last_us_[i] = now; ch_ever_[i] = true; ch_unknown_[i] = false;
      if (refresh) { ++st.ctrl_refreshes; ev('D', "%s demand %.1f%% refreshed", c.name, t / 2.0f); }
      else { ++st.ctrl_changes; ev('I', "%s demand -> %.1f%%", c.name, t / 2.0f); }
    }
  }
  void reset_control_state() {
    for (int i = 0; i < CH_COUNT; ++i) {
      // After any (re)join we don't know what the equipment is doing (e.g. this ESP32 rebooted mid-call),
      // so every channel is resent once: the current demand, or an explicit 0 (always allowed).
      sent_demand[i] = 0; confirmed[i] = 0; ch_last_us_[i] = 0; ch_ever_[i] = false; ch_unknown_[i] = true;
    }
  }

  void ev(char lvl, const char *fmt, ...) {
    if (!event_fn) return;
    char b[160]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof(b), fmt, a); va_end(a);
    event_fn(lvl, b);
  }
  static std::string hex(const uint8_t *d, size_t n) {
    char b[64]; cn::to_hex(d, n, b, sizeof(b)); return b;
  }
  uint32_t rnd() { return rand_fn ? rand_fn() : 0x12345678u; }
  void new_session() {
    session[0] = NODE_TYPE;  // first session byte = node type (all three devices do this)
    bool any = false;
    for (int i = 1; i < 8; ++i) { session[i] = uint8_t(rnd() >> 8); any |= session[i] != 0; }
    if (!any) session[7] = 1;
  }
  void schedule(const Out &o, int64_t frame_end) {
    if (tx_pending_) ev('W', "replaced unsent %s with %s", tx_.why, o.why);
    tx_ = o; tx_pending_ = true; tx_ref_us_ = frame_end; tx_due_ = frame_end + cfg.reply_delay_us;
  }
  void schedule_ack(uint8_t b3, uint8_t b4, uint8_t b5, uint8_t mt, int64_t end, const char *why) {
    uint8_t q[17] = {0x06, 0x00, 0x00};
    memcpy(q + 3, mac + 2, 6); memcpy(q + 9, session, 8);
    Out o; build(o, COORD, addr, subnet, b3, b4, b5, mt, 0xA0, q, 17, why);
    schedule(o, end);
  }
  void queue_reply(const Out &r) {
    for (const Out &q : outbox_)
      if (q.len == r.len && memcmp(q.d, r.d, r.len) == 0) { ++st.duplicate_requests; return; }
    if (outbox_.size() >= 6) { ++st.dropped_responses; ev('W', "reply queue full, dropped %s", r.why); return; }
    outbox_.push_back(r);
  }
  void remember_coord(const uint8_t *id) {
    if (have_coord && memcmp(id, coord_id, 14) != 0)
      ev('W', "air handler ID changed to %s (it restarted?)", hex(id, 14).c_str());
    memcpy(coord_id, id, 14); have_coord = true;
  }
  void on_discovery(uint8_t filter, int64_t end) {
    if (filter != 0x00 && filter != NODE_TYPE) return;
    if (state == State::ADDRESSED) {
      // The air handler only searches for type 01 when it has no thermostat (logs 11/12).
      if (filter != NODE_TYPE) return;
      drop(end, "air handler is searching for a thermostat (it restarted or dropped us)");
    }
    if (state == State::WAIT_SET_ADDRESS) state = State::UNADDRESSED;
    const int64_t span = cfg.slot_max_us - cfg.slot_min_us;
    slot_due_ = end + cfg.slot_min_us + int64_t(rnd() % uint32_t(span / MS)) * MS;
    slot_armed_ = true; slot_traffic_ = false;
  }
  void on_set_address(const uint8_t *p, uint8_t n, int64_t end) {
    if (n < 19 || state != State::WAIT_SET_ADDRESS) return;
    if (memcmp(p + 2, mac, 8) != 0) return;  // for someone else
    if (memcmp(p + 10, session, 8) != 0) { ev('W', "Set Address with our MAC but an old session; ignored"); return; }
    if (p[18] != 0x01) { ev('W', "Set Address without write-enable; ignored"); return; }
    if (p[0] == 0x00 || p[1] == 0x00) { drop(end, "air handler assigned address 0"); return; }
    Out o; build(o, COORD, 0x00, 0x00, 0, 0, 0, 0xFA, 0x20, p, n, "set address ack");
    schedule(o, end);
    join_addr_ = p[0]; join_subnet_ = p[1]; pending_join_ = true;
  }
  void finish_join(int64_t now) {
    addr = join_addr_; subnet = join_subnet_;
    new_session();  // CTK02 starts a new session once addressed
    state = State::ADDRESSED; joined_us = now; st.last_poll_us = now; ++st.joins;
    reset_control_state();  // after a (re)join, send every active demand again
    next_req_us_ = now + cfg.first_request_us;
    ev('I', "JOINED as address %02X subnet %02X, session %s", addr, subnet, hex(session, 8).c_str());
  }
};

// ====================================================================== ESP32 glue
#ifndef CN_NATIVE_TEST
// Bus pins. DevKit: TX 17 / RX 16. Another board (e.g. the M5Stack Dial, Port B: TX 2 / RX 1)
// defines CTN_TX_GPIO / CTN_RX_GPIO in a small header listed BEFORE this file in `includes:`.
#ifndef CTN_TX_GPIO
#define CTN_TX_GPIO 17
#endif
#ifndef CTN_RX_GPIO
#define CTN_RX_GPIO 16
#endif
constexpr int TX_GPIO = CTN_TX_GPIO;
constexpr int RX_GPIO = CTN_RX_GPIO;
constexpr uart_port_t PORT = UART_NUM_2;

struct Msg { char level; char text[159]; };

inline Node &node() { static Node n; return n; }
inline QueueHandle_t &events() { static QueueHandle_t q = nullptr; return q; }
inline bool &started() { static bool s = false; return s; }

inline void push_event(char level, const char *text) {
  Msg m; m.level = level; strncpy(m.text, text, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = 0;
  if (events()) xQueueSend(events(), &m, 0);
}
inline uint32_t esp_rand() { return esp_random(); }

inline void push_monitor(const uint8_t *d, size_t n, int64_t last_us) {
  Frame f; f.len = uint16_t(n); memcpy(f.d, d, n); f.last_us = last_us;
  if (xQueueSend(cn::queue(), &f, 0) != pdTRUE) cn::queue_overflow() = cn::queue_overflow() + 1;
}

inline void node_task(void *) {
  uint8_t buf[129];
  Node &nd = node();
  cn::Decoder &dec = cn::decoder();
  const int64_t tick_us = int64_t(portTICK_PERIOD_MS) * 1000;
  for (;;) {
    int64_t now = esp_timer_get_time();
    int64_t wait_us = 20 * MS;
    const int64_t dl = nd.next_deadline();
    if (dl != INT64_MAX) wait_us = dl - now;
    if (wait_us > 20 * MS) wait_us = 20 * MS;
    int n = 0;
    if (wait_us >= tick_us + 1000) {
      n = uart_read_bytes(PORT, buf, 1, pdMS_TO_TICKS((wait_us - 1000) / 1000));
    } else if (wait_us > 0) {
      // Closer than one RTOS tick: wait precisely, but keep checking for bytes.
      const int64_t until = now + wait_us;
      while (esp_timer_get_time() < until) {
        size_t avail = 0; uart_get_buffered_data_len(PORT, &avail);
        if (avail) { n = uart_read_bytes(PORT, buf, 1, 0); break; }
        esp_rom_delay_us(200);
      }
    }
    now = esp_timer_get_time();
    if (n > 0) {
      size_t more = 0; uart_get_buffered_data_len(PORT, &more);
      if (more > sizeof(buf) - 1) more = sizeof(buf) - 1;
      if (more) { int m = uart_read_bytes(PORT, buf + 1, more, 0); if (m > 0) n += m; }
      for (int i = 0; i < n; ++i) {
        const int64_t ts = now - int64_t(n - 1 - i) * BYTE_US;
        nd.on_byte(ts);
        dec.feed(buf[i], ts, [&](const Frame &f) {
          if (!nd.on_frame(f, ts)) push_monitor(f.d, f.len, f.last_us);
        });
      }
    } else if (dec.pending() && now - dec.last_ts() > cn::PARTIAL_RESET_US) {
      dec.reset_partial();
    }
    nd.tick(now);
    Out o;
    size_t inflight = 0; uart_get_buffered_data_len(PORT, &inflight);
    const bool busy = inflight > 0 || (dec.pending() > 0 && now - dec.last_ts() < 20 * MS);
    if (nd.take_tx(now, busy, o)) {
      const int64_t start = esp_timer_get_time();
      uart_write_bytes(PORT, o.d, o.len);
      nd.tx_started(o, start);
      push_monitor(o.d, o.len, start + int64_t(o.len) * BYTE_US);
    }
  }
}

inline void set_mac_from_string(const std::string &s) {
  Node &nd = node();
  if (s == "auto" || s.empty()) {
    uint8_t m[6] = {};
    esp_read_mac(m, ESP_MAC_WIFI_STA);
    nd.mac[0] = 0; nd.mac[1] = 0; memcpy(nd.mac + 2, m, 6);
    return;
  }
  int k = 0;
  for (size_t i = 0; i + 1 < s.size() && k < 8;) {
    if (!isxdigit((unsigned char)s[i])) { ++i; continue; }
    nd.mac[k++] = uint8_t(strtoul(s.substr(i, 2).c_str(), nullptr, 16));
    i += 2;
  }
}

// Call from on_boot (early). mac: "auto" (00 00 + this ESP32's MAC) or 16 hex digits.
inline void start(const std::string &mac) {
  if (started()) return;
  set_mac_from_string(mac);
  uart_config_t c;
  memset(&c, 0, sizeof(c));
  c.baud_rate = 9600;
  c.data_bits = UART_DATA_8_BITS;
  c.parity = UART_PARITY_DISABLE;
  c.stop_bits = UART_STOP_BITS_1;
  c.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  c.source_clk = UART_SCLK_DEFAULT;
  esp_err_t e1 = uart_param_config(PORT, &c);
  // TX on GPIO17: the UART holds it HIGH (idle) from here on, so the
  // auto-direction RS-485 module stays in receive until we send.
  esp_err_t e2 = uart_set_pin(PORT, TX_GPIO, RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
  esp_err_t e3 = uart_driver_install(PORT, 4096, 1024, 0, nullptr, 0);
  uart_set_rx_full_threshold(PORT, 1);
  uart_set_rx_timeout(PORT, 2);
  cn::queue() = xQueueCreate(48, sizeof(Frame));
  events() = xQueueCreate(24, sizeof(Msg));
  if (e1 != ESP_OK || e2 != ESP_OK || e3 != ESP_OK || !cn::queue() || !events()) {
    ESP_LOGE(TAG, "UART start failed (param=%d pin=%d install=%d)", e1, e2, e3);
    return;
  }
  Node &nd = node();
  nd.event_fn = push_event;
  nd.rand_fn = esp_rand;
  nd.begin(esp_timer_get_time());
  xTaskCreatePinnedToCore(node_task, "cn_node", 6144, nullptr, 12, nullptr, 1);
  started() = true;
  cn::started() = true;  // lets cn::service() drain the shared monitor queue
  ESP_LOGI(TAG, "ComfortNet thermostat node on UART2 TX=GPIO%d RX=GPIO%d. Control only while Control enabled is ON.",
           TX_GPIO, RX_GPIO);
}

// Call from an interval (20 ms). Logs node events and runs the frame monitor.
inline void service(const std::string &wall, bool log_all) {
  if (!started()) return;
  Msg m;
  int budget = 12;
  while (budget-- > 0 && xQueueReceive(events(), &m, 0) == pdTRUE) {
    if (m.level == 'E') ESP_LOGE(TAG, "[%s] %s", wall.c_str(), m.text);
    else if (m.level == 'W') ESP_LOGW(TAG, "[%s] %s", wall.c_str(), m.text);
    else if (m.level == 'I') ESP_LOGI(TAG, "[%s] %s", wall.c_str(), m.text);
    else ESP_LOGD(TAG, "[%s] %s", wall.c_str(), m.text);
  }
  cn::service(wall, log_all);
}

inline void summary() {
  const Stats &s = node().st;
  ESP_LOGI(TAG,
           "NODE %s addr=%02X polls=%lu replies=%lu acks=%lu data_rx=%lu sent=%lu acked=%lu resends=%lu "
           "dropped=%lu joins=%lu drops=%lu echoes=%lu busy=%lu blocked=%lu late=%lu req=%lu/%lu timeouts=%lu | "
           "reply min=%lu avg=%lu max=%lu ms",
           state_name(node().state), node().addr, (unsigned long)s.polls, (unsigned long)s.poll_replies,
           (unsigned long)s.acks_sent, (unsigned long)s.data_rx, (unsigned long)s.responses_sent,
           (unsigned long)s.responses_acked, (unsigned long)s.resends, (unsigned long)s.dropped_responses,
           (unsigned long)s.joins, (unsigned long)s.drops, (unsigned long)s.echoes, (unsigned long)s.busy_skips,
           (unsigned long)s.blocked, (unsigned long)s.late_tx, (unsigned long)s.request_replies,
           (unsigned long)s.requests_sent, (unsigned long)s.request_timeouts,
           (unsigned long)(s.reply.n ? s.reply.min_us / 1000 : 0), (unsigned long)(s.reply.avg_us() / 1000),
           (unsigned long)(s.reply.max_us / 1000));
}

inline bool joined() { return node().state == State::ADDRESSED; }
inline std::string status() { return state_name(node().state); }
inline float seconds_since_poll() {
  const int64_t t = node().st.last_poll_us;
  return (joined() && t) ? (esp_timer_get_time() - t) / 1e6f : NAN;
}
inline std::string mac_string() { char b[32]; cn::to_hex(node().mac, 8, b, sizeof(b)); return b; }
inline void rejoin() { node().rejoin_request = true; }

// ---- control API for the YAML (called from the main loop)
// Turning control ON: forget any demand requested while it was OFF, so nothing stale goes out.
// The control loop sets fresh demands on its next tick (within 1 s), starting again in stage 1.
inline void set_control_enabled(bool on) {
  if (on && !node().control_enabled.load())
    for (int i = 0; i < CH_COUNT; ++i) node().want[i].store(0);
  node().control_enabled.store(on);
}
inline void set_demand(int ch, uint8_t demand) { node().set_demand(ch, demand); }
// Plain-English summary of what is on the bus right now, e.g. "HEAT 60% | FAN 0%".
inline std::string equipment_call() {
  const Node &n = node();
  if (!joined()) return "not joined";
  std::string out;
  char b[40];
  for (int i = 0; i < CH_COUNT; ++i) {
    if (!n.sent_demand[i] && i != CH_HEAT && i != CH_COOL) continue;
    snprintf(b, sizeof(b), "%s%s %.0f%%", out.empty() ? "" : " | ", CHANS[i].name, n.sent_demand[i] / 2.0f);
    out += b;
  }
  return out;
}
inline float confirmed_pct(int ch) { return (ch >= 0 && ch < CH_COUNT) ? node().confirmed[ch] / 2.0f : NAN; }
inline float sent_pct(int ch) { return (ch >= 0 && ch < CH_COUNT) ? node().sent_demand[ch] / 2.0f : NAN; }
inline void control_summary() {
  const Node &n = node();
  const Stats &s = n.st;
  ESP_LOGI(TAG, "CONTROL %s | sent: heat %u cool %u fan %u backup %u dehum %u | echoed: heat %u cool %u | changes=%lu "
                "refreshes=%lu echoes=%lu lost=%lu interlocks=%lu",
           n.control_enabled.load() ? "ENABLED" : "disabled", n.sent_demand[CH_HEAT], n.sent_demand[CH_COOL],
           n.sent_demand[CH_FAN], n.sent_demand[CH_BACKUP], n.sent_demand[CH_DEHUM], n.confirmed[CH_HEAT],
           n.confirmed[CH_COOL], (unsigned long)s.ctrl_changes, (unsigned long)s.ctrl_refreshes,
           (unsigned long)s.ctrl_confirmed, (unsigned long)s.ctrl_lost, (unsigned long)s.interlocks);
}
#endif

}  // namespace ctn
