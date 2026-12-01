// Native test harness: runs the real ctn::Node logic on Linux behind a
// pseudo-terminal, with 9600-baud wire timing simulated in both directions,
// so fake_air_handler.py can be pointed at it exactly as at the ESP32.
//   g++ -std=gnu++17 -O1 -DCN_NATIVE_TEST -I. -I.. -include esphome_log.h node_sim.cpp -o node_sim
//   ./node_sim [--echo] [--mac 0000A1B2C3D4E5F6]
bool g_show_frames = false;
#include <csignal>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <deque>
#include <random>
#include <string>
#include <new>
#include <cstring>

#include "../thermostat/comfortnet_node.h"

static int64_t now_us() {
  timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
  return int64_t(t.tv_sec) * 1000000 + t.tv_nsec / 1000;
}
static std::mt19937 rng(std::random_device{}());
static uint32_t rnd() { return rng(); }
static volatile sig_atomic_t g_reboot = 0;
static void on_usr1(int) { g_reboot = 1; }
static void event(char lvl, const char *m) { printf("[%c][node] %s\n", lvl, m); fflush(stdout); }

int main(int argc, char **argv) {
  bool echo = false;
  double refresh_s = 300;
  std::string mac = "0000A0B1C2D3E4F5";
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--echo") echo = true;
    if (a == "--mac" && i + 1 < argc) mac = argv[++i];
    if (a == "--refresh" && i + 1 < argc) refresh_s = atof(argv[++i]);
  }
  int m = posix_openpt(O_RDWR | O_NOCTTY);
  grantpt(m); unlockpt(m);
  termios t; tcgetattr(m, &t); cfmakeraw(&t); tcsetattr(m, TCSANOW, &t);
  fcntl(m, F_SETFL, O_NONBLOCK);
  printf("PTY %s\n", ptsname(m)); fflush(stdout);

  signal(SIGUSR1, on_usr1);
  ctn::Node nd;
  for (int i = 0; i < 8; ++i) nd.mac[i] = uint8_t(strtoul(mac.substr(i * 2, 2).c_str(), nullptr, 16));
  nd.event_fn = event; nd.rand_fn = rnd;
  nd.cfg.refresh_every_us = int64_t(refresh_s * 1e6);
  nd.begin(now_us());
  fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);  // control commands on stdin: "en 1", "d <ch> <hex>"
  std::string cmdline;
  cn::Decoder dec;
  struct B { uint8_t b; int64_t at; };
  std::deque<B> rxq, txq;          // bytes "on the wire"
  int64_t rx_wire_free = 0, tx_wire_free = 0, last_report = now_us();

  for (;;) {
    pollfd p{m, POLLIN, 0};
    ::poll(&p, 1, 0);
    uint8_t buf[512];
    ssize_t n = read(m, buf, sizeof(buf));
    int64_t now = now_us();
    if (g_reboot) {  // simulate the ESP32 losing power for 5 s, then booting fresh
      g_reboot = 0;
      printf("[SIM] power off 5 s\n"); fflush(stdout);
      int64_t until = now + 5000000;
      while (now_us() < until) { if (read(m, buf, sizeof(buf)) < 0) usleep(1000); }
      uint8_t mac8[8]; memcpy(mac8, nd.mac, 8);
      nd.~Node(); new (&nd) ctn::Node();
      memcpy(nd.mac, mac8, 8); nd.event_fn = event; nd.rand_fn = rnd; nd.begin(now_us());
      rxq.clear(); txq.clear(); dec.reset_partial();
      printf("[SIM] booted\n"); fflush(stdout);
      continue;
    }
    { char cb[64]; ssize_t k = read(0, cb, sizeof(cb));
      for (ssize_t j = 0; j < k; ++j) {
        if (cb[j] != '\n') { cmdline += cb[j]; continue; }
        unsigned ch = 0, v = 0;
        if (sscanf(cmdline.c_str(), "en %u", &v) == 1) { nd.control_enabled.store(v != 0); printf("[SIM] control %u\n", v); }
        else if (sscanf(cmdline.c_str(), "d %u %x", &ch, &v) == 2) { nd.set_demand(int(ch), uint8_t(v)); printf("[SIM] want[%u]=%02X\n", ch, v); }
        fflush(stdout); cmdline.clear();
      } }
    for (ssize_t i = 0; i < n; ++i) {   // each byte takes 1.042 ms to arrive
      rx_wire_free = std::max(rx_wire_free, now) + cn::BYTE_US;
      rxq.push_back({buf[i], rx_wire_free});
    }
    while (!rxq.empty() && rxq.front().at <= now) {
      B b = rxq.front(); rxq.pop_front();
      nd.on_byte(b.at);
      dec.feed(b.b, b.at, [&](const cn::Frame &f) { nd.on_frame(f, b.at); });
    }
    if (rxq.empty() && dec.pending() && now - dec.last_ts() > cn::PARTIAL_RESET_US) dec.reset_partial();
    while (!txq.empty() && txq.front().at <= now) {
      B b = txq.front(); txq.pop_front();
      if (write(m, &b.b, 1) != 1) {}
    }
    nd.tick(now);
    ctn::Out o;
    const bool busy = !rxq.empty() || (dec.pending() && now - dec.last_ts() < 20000);
    if (nd.take_tx(now, busy, o)) {
      nd.tx_started(o, now);
      tx_wire_free = std::max(tx_wire_free, now);
      for (int i = 0; i < o.len; ++i) {
        tx_wire_free += cn::BYTE_US;
        txq.push_back({o.d[i], tx_wire_free});
        if (echo) { rx_wire_free = tx_wire_free; rxq.push_back({o.d[i], tx_wire_free}); }
      }
    }
    if (now - last_report > 60000000) {
      last_report = now;
      const auto &s = nd.st;
      printf("[S] state=%s polls=%u acks=%u sent=%u acked=%u resends=%u joins=%u drops=%u echoes=%u busy=%u "
             "blocked=%u late=%u req=%u/%u ctl=%u/%u/%u lost=%u il=%u reply min=%lld avg=%lld max=%lld us\n",
             ctn::state_name(nd.state), s.polls, s.acks_sent, s.responses_sent, s.responses_acked, s.resends, s.joins,
             s.drops, s.echoes, s.busy_skips, s.blocked, s.late_tx, s.request_replies, s.requests_sent, s.ctrl_changes, s.ctrl_refreshes, s.ctrl_confirmed, s.ctrl_lost, s.interlocks,
             (long long)(s.reply.n ? s.reply.min_us : 0), (long long)s.reply.avg_us(), (long long)s.reply.max_us);
      fflush(stdout);
    }
    usleep(150);
  }
}
