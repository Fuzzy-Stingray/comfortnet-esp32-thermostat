#!/usr/bin/env python3
"""
Fake Goodman air handler for bench-testing the ESP32 thermostat node.

It plays the MBVC2000AA-1AD's part on the ComfortNet bus (the coordinator at
address FF), byte-for-byte the way bus captures show it:
  discovery broadcast -> set address -> get node ID (7B) -> node list (14)
  -> message 05 -> shared-data sectors (7D) -> polls every ~0.7 s,
  plus fake heat-pump traffic the thermostat must ignore, and canned answers to
  the thermostat's read-only requests (outdoor temperature, status).

It checks every frame the thermostat sends: checksum, address, node type,
ACK contents (MAC + session), reply contents, and that it NEVER sends a
control command (message 03). At the end it prints PASS/FAIL per test.

Windows:  py fake_air_handler.py COM5
          py fake_air_handler.py COM5 --control --minutes 30     (control-v1 test)
          py fake_air_handler.py COM5 --minutes 60 --chaos
          py fake_air_handler.py COM5 --reboot-test --silence-test
Keys while running (Windows console): s = summary, r = air-handler reboot
test, x = silence test, q = quit.

Before running: Device Manager > Ports > USB Serial Port (COMx) > Properties >
Port Settings > Advanced > Latency Timer = 1 ms. With the default 16 ms the
timing numbers are off by up to 16 ms (the thermostat itself is not affected).

Needs: Python 3.8+ and pyserial (py -m pip install pyserial).
"""
import argparse
import collections
import datetime
import os
import queue
import random
import statistics
import sys
import threading
import time

BYTE_S = 10.0 / 9600.0                 # one byte on the wire at 9600 8N1
COORD_MAC = bytes.fromhex("0000090F00000001")   # example coordinator MAC (Goodman/Daikin prefix 00:00:09)

# ---- payloads captured from a real MBVC2000 / DSZC18036 cold start (serial numbers zeroed)
AH_SECTOR = bytes.fromhex(
    "03ac0c00090003010701204d4256433230303041412d314144003030303030303030303000ffffffffffff0241090200"
    "d0078c64640870050f0f78a0b4c80000003c0000c8001e003c0064c800c2013c00a4c81ec2013c64a464001e001e00c8"
    "c8001e001e00646486c83c0fc8aa03040106f05d041901010a5e08e600de229d028100010a0000000000000000000006"
    "110703500550065008640a780f9614c80000aa26a105040106f05d1a87")
HP_SECTOR = bytes.fromhex(
    "05840c000900050005012044535a433138303336314145003030303030303030303000ffffffffffffffff0237020206"
    "0202e2044432015502e20444321f4b0000321e00321e0f0000000000643c0000321e00643c000052c201643c321e52c2"
    "01323c0f030c06040101020601010104e851aaf209050c06040101010601010404e651b6e2")
NODE_LIST_1 = bytes.fromhex("03010000000000000000000000000000")
NODE_LIST_2 = bytes.fromhex("03010500000000000000000000000000")
# canned answers to the thermostat's read-only requests: (mt, target node type) -> payload
ANSWERS = {
    (0x07, 0x05): bytes.fromhex("00027983"),                    # outdoor temp 55.9 F
    (0x02, 0x03): bytes.fromhex("0014") + bytes(20),            # air handler status (idle)
    (0x02, 0x05): bytes.fromhex("000c") + bytes(12),            # heat pump status (idle)
    (0x01, 0x03): bytes.fromhex("0008f02002000901d007"),        # air handler config
    (0x01, 0x05): bytes.fromhex("0005022202010601020000"),      # heat pump config
}


def outdoor_payload(t_f):
    """0x87 sensor reply: 00 02 <lo> <hi>; bit 15 valid, bit 14 negative, bits 13-4 whole, 3-0 sixteenths."""
    neg = t_f < 0
    t = abs(t_f)
    v = 0x8000 | (0x4000 if neg else 0) | ((int(t) & 0x3FF) << 4) | (int(round((t - int(t)) * 16)) & 0x0F)
    return bytes([0x00, 0x02, v & 0xFF, v >> 8])


def set_faults(ah_crit=None, ah_minor=None, hp_crit=None, hp_minor=None):
    """Put fault codes into the canned status answers (status data bytes 0/1)."""
    ah = bytearray(ANSWERS[(0x02, 0x03)]); hp = bytearray(ANSWERS[(0x02, 0x05)])
    if ah_crit is not None: ah[2] = ah_crit
    if ah_minor is not None: ah[3] = ah_minor
    if hp_crit is not None: hp[2] = hp_crit
    if hp_minor is not None: hp[3] = hp_minor
    ANSWERS[(0x02, 0x03)] = bytes(ah); ANSWERS[(0x02, 0x05)] = bytes(hp)


def console():
    """Type while the bench runs:  o 50   (outdoor 50 F)   af 0B / hf 03 (critical fault, hex)
    am 0B / hm 03 (minor fault)   clear (all faults 0)"""
    import sys
    for line in sys.stdin:
        w = line.strip().split()
        if not w:
            continue
        try:
            if w[0] == "o":
                ANSWERS[(0x07, 0x05)] = outdoor_payload(float(w[1])); print(">> outdoor now %s F" % w[1])
            elif w[0] in ("af", "am", "hf", "hm"):
                v = int(w[1], 16)
                set_faults(**{{"af": "ah_crit", "am": "ah_minor", "hf": "hp_crit", "hm": "hp_minor"}[w[0]]: v})
                print(">> %s fault now %02X" % (w[0], v))
            elif w[0] == "clear":
                set_faults(0, 0, 0, 0); print(">> faults cleared")
            else:
                print(">> commands: o <F> | af/am/hf/hm <hex> | clear")
        except (IndexError, ValueError):
            print(">> commands: o <F> | af/am/hf/hm <hex> | clear")


ALLOWED_FROM_NODE = {0xF9, 0xFA, 0xFB, 0x94, 0x85, 0xFD, 0x01, 0x02, 0x07}
# control commands exactly as the CTK02 sends them: cmd -> (hdr b3, hdr b4, fan format, name, echoed by heat pump)
CONTROL = {0x64: (0x01, 0x64, False, "HEAT", True), 0x65: (0x01, 0x65, False, "COOL", True),
           0x66: (0x01, 0x66, True, "FAN", False), 0x67: (0x01, 0x67, False, "BACKUP HEAT", False),
           0x62: (0x02, 0x05, False, "DEHUMIDIFY", True)}


def control_demand(f):
    """Demand byte of a well-formed control frame, else None."""
    p = f.payload
    if f.mt != 0x03 or f.cls != 0x20 or not p or p[0] not in CONTROL:
        return None
    b3, b4, fan, _, _ = CONTROL[p[0]]
    if f.hdr != bytes([b3, b4, 0]) or len(p) != (5 if fan else 4) or p[1] != 0 or p[2] != 0x60:
        return None
    if fan and p[3] != 0:
        return None
    d = p[4] if fan else p[3]
    return d if d <= 0xC8 else None
MT_NAMES = {0x00: "poll", 0x01: "get-config", 0x02: "get-status", 0x03: "CONTROL", 0x05: "msg-05",
            0x07: "get-sensor", 0x14: "node-list", 0x79: "discovery", 0x7A: "set-address",
            0x7B: "get-node-id", 0x7D: "sector"}


def mt_name(mt):
    n = MT_NAMES.get(mt & 0x7F, "%02X" % mt)
    return n + (" reply" if mt & 0x80 and mt != 0x00 else "")


def hexs(b):
    return ":".join("%02X" % x for x in b)


def check_bytes(d):
    a, b = 0xAA, 0
    for x in d:
        a = (a + x) % 255
        b = (b + a) % 255
    a1 = (255 - b) % 255
    x = (a1 - a) % 255
    y = (255 - a1) % 255
    return bytes([x or 255, y or 255])


def checksum_ok(d):
    a, b = 0xAA, 0
    for x in d:
        a = (a + x) % 255
        b = (b + a) % 255
    return a == 0 and b == 0


def build(dst, src, sub, b3, b4, b5, nt, mt, cls, payload=b""):
    h = bytes([dst, src, sub, b3, b4, b5, nt, mt, cls, len(payload)]) + bytes(payload)
    return h + check_bytes(h)


class Frame:
    __slots__ = ("d", "t0", "t1")

    def __init__(self, d, t0, t1):
        self.d, self.t0, self.t1 = d, t0, t1   # bytes, time first byte started, time last byte ended

    dst = property(lambda s: s.d[0])
    src = property(lambda s: s.d[1])
    sub = property(lambda s: s.d[2])
    hdr = property(lambda s: s.d[3:6])
    nt = property(lambda s: s.d[6])
    mt = property(lambda s: s.d[7])
    cls = property(lambda s: s.d[8])
    payload = property(lambda s: s.d[10:10 + s.d[9]])


class Decoder:
    def __init__(self):
        self.buf = []          # (byte, time)
        self.junk = 0
        self.bad = 0

    def feed(self, data, t_last):
        n = len(data)
        for i, x in enumerate(data):
            self.buf.append((x, t_last - (n - 1 - i) * BYTE_S))
        out = []
        while len(self.buf) >= 10:
            b = [v for v, _ in self.buf[:10]]
            if b[2] not in (0, 2) or b[8] not in (0x20, 0xA0):
                self.buf.pop(0)
                self.junk += 1
                continue
            n = 12 + b[9]
            if len(self.buf) < n:
                break
            d = bytes(v for v, _ in self.buf[:n])
            if checksum_ok(d):
                out.append(Frame(d, self.buf[0][1] - BYTE_S, self.buf[n - 1][1]))
                del self.buf[:n]
            else:
                self.bad += 1
                self.buf.pop(0)
        return out

    def stale(self, now):
        if self.buf and now - self.buf[-1][1] > 0.2:
            self.junk += len(self.buf)
            self.buf = []


# ------------------------------------------------------------------ serial port
class Port:
    def __init__(self, name):
        try:
            import serial  # pyserial
        except ImportError:
            serial = None
        if serial is not None:
            self.s = serial.Serial(name, 9600, bytesize=8, parity="N", stopbits=1, timeout=0.002)
            self.fd = None
        elif os.name == "posix":             # test harness only (pseudo-terminal)
            import termios
            import tty
            self.s = None
            self.fd = os.open(name, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            tty.setraw(self.fd)
            attrs = termios.tcgetattr(self.fd)
            attrs[4] = attrs[5] = termios.B9600
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        else:
            sys.exit("pyserial is not installed. Run:  py -m pip install pyserial")

    def write(self, b):
        if self.s is not None:
            self.s.write(b)
        else:
            os.write(self.fd, b)

    def read(self):
        if self.s is not None:
            n = self.s.in_waiting
            return self.s.read(n if n else 1)
        import select
        r, _, _ = select.select([self.fd], [], [], 0.002)
        if not r:
            return b""
        try:
            return os.read(self.fd, 512)
        except BlockingIOError:
            return b""


# ------------------------------------------------------------------ the bench
class Stats:
    def __init__(self):
        self.lat = collections.defaultdict(list)    # kind -> [ms]
        self.count = collections.Counter()
        self.fail = collections.Counter()
        self.notes = []


class Bench:
    def __init__(self, args):
        self.a = args
        self.port = Port(args.port)
        self.q = queue.Queue()
        self.dec = Decoder()
        self.sent_recent = collections.deque(maxlen=8)  # (bytes, time) for echo detection
        self.echoes = 0
        self.st = Stats()
        self.log = open(args.log, "w", buffering=1, encoding="utf-8")
        self.t_start = time.perf_counter()
        self.new_coord_session()
        self.node_addr = 0
        self.node_mac = None
        self.node_session = None
        self.joined = False
        self.join_times = []
        self.last_tx_end = 0.0
        self.last_rx_end = 0.0
        self.withheld = None
        self.missed = 0
        self.ctl = {}                 # control cmd -> (demand, time last received)
        self.timeline = []
        self.refresh_warned = set()
        self.running = True
        self.pending_answers = []                     # (due time, frame to send)
        threading.Thread(target=self.reader, daemon=True).start()

    # ---------- plumbing
    def t(self):
        return time.perf_counter() - self.t_start

    def say(self, msg, level="INFO"):
        line = "[%9.3f] %-5s %s" % (self.t(), level, msg)
        print(line, flush=True)
        self.log.write(line + "\n")

    def fail(self, key, msg):
        self.st.fail[key] += 1
        self.say("FAIL %s: %s" % (key, msg), "FAIL")

    def new_coord_session(self):
        self.coord_session = bytes([0x03] + [random.randrange(256) for _ in range(7)])
        self.coord_id = COORD_MAC[2:] + self.coord_session

    def reader(self):
        while self.running:
            data = self.port.read()
            now = time.perf_counter()
            if not data:
                self.dec.stale(now)
                continue
            for f in self.dec.feed(data, now):
                if any(f.d == b and now - t < 1.0 for b, t in self.sent_recent):
                    self.echoes += 1
                    continue
                self.log.write("[%9.3f]  <<< %s\n" % (f.t1 - self.t_start, hexs(f.d)))
                self.q.put(f)

    def send(self, frame, gap_after_rx=0.105):
        # keep the real air handler's rhythm: ~105 ms after the bus goes quiet
        wait = self.last_rx_end + gap_after_rx - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        t0 = time.perf_counter()
        self.port.write(frame)
        self.last_tx_end = t0 + len(frame) * BYTE_S
        self.sent_recent.append((frame, t0))
        self.log.write("[%9.3f] >>>  %s\n" % (t0 - self.t_start, hexs(frame)))
        return self.last_tx_end

    def get(self, timeout):
        """Next frame from the thermostat (or None)."""
        try:
            f = self.q.get(timeout=max(0.0, timeout))
        except queue.Empty:
            return None
        self.last_rx_end = f.t1
        self.validate(f)
        return f

    def drain(self, quiet=0.15):
        """Collect anything the thermostat sends during 'quiet' seconds."""
        out = []
        end = time.perf_counter() + quiet
        while True:
            f = self.get(end - time.perf_counter())
            if f is None:
                return out
            out.append(f)

    # ---------- checks applied to every thermostat frame
    def validate(self, f):
        self.st.count["frames from thermostat"] += 1
        if f.nt != 0x01:
            self.fail("node type", "frame with node type %02X: %s" % (f.nt, hexs(f.d)))
        if f.cls == 0x20 and f.mt == 0x03:
            if not self.a.control and control_demand(f) != 0:   # an all-off (0 %) command is harmless
                self.fail("NO CONTROL COMMANDS", "THERMOSTAT SENT A CONTROL COMMAND: %s" % hexs(f.d))
            elif control_demand(f) is None:
                self.fail("control rules", "malformed control frame: %s" % hexs(f.d))
        elif f.cls == 0x20 and f.mt not in ALLOWED_FROM_NODE:
            self.fail("allowed messages", "unexpected message %02X: %s" % (f.mt, hexs(f.d)))
        if f.dst != 0xFF:
            self.fail("addressing", "frame not addressed to the air handler: %s" % hexs(f.d))
        if self.joined and f.src not in (self.node_addr,):
            self.fail("addressing", "frame from address %02X while joined as %02X" % (f.src, self.node_addr))
        if f.cls == 0xA0:
            self.check_ack_payload(f)

    def check_ack_payload(self, f):
        p = f.payload
        if len(p) != 17 or p[:3] != b"\x06\x00\x00":
            self.fail("ACK format", "bad ACK payload %s" % hexs(p))
            return
        if self.node_mac and p[3:9] != self.node_mac[2:]:
            self.fail("ACK format", "ACK MAC %s does not match %s" % (hexs(p[3:9]), hexs(self.node_mac)))
        if self.node_session and p[9:17] != self.node_session:
            if p[9] != 0x01:
                self.fail("ACK format", "session does not start with 01: %s" % hexs(p[9:17]))
            self.say("thermostat session is now %s" % hexs(p[9:17]))
            self.node_session = p[9:17]

    def latency(self, kind, f, check=True):
        ms = (f.t0 - self.last_tx_end) * 1000.0
        self.st.lat[kind].append(ms)
        if check and (ms < 95 or ms > 200):
            self.st.count["replies outside 95-200 ms"] += 1
            self.say("%s reply after %.1f ms (outside 95-200 ms)" % (kind, ms), "WARN")
        return ms

    # ---------- coordinator messages
    def poll(self, addr):
        return self.send(build(addr, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x00, 0xA0, b"\x00\x00\x00" + self.coord_id))

    def ack_to_node(self, f):
        self.send(build(self.node_addr, 0xFF, 0x02, f.hdr[0], f.hdr[1], f.hdr[2], 0xA5, f.mt, 0xA0,
                        b"\x06\x00\x00" + self.coord_id))

    def fake_heat_pump_cycle(self):
        """Poll address 02 and answer as the heat pump would: the thermostat must stay quiet."""
        self.poll(0x02)
        time.sleep(0.105)
        hp_id = bytes.fromhex("000000000002" "0500000000000001")   # example heat pump MAC tail + session
        self.send(build(0xFF, 0x02, 0x02, 0, 0, 0, 0x05, 0x00, 0xA0, b"\x06\x00\x00" + hp_id), gap_after_rx=0)
        for f in self.drain(0.15):
            self.fail("stays quiet", "thermostat transmitted during heat-pump traffic: %s" % hexs(f.d))

    def discovery(self, flt):
        return self.send(build(0x00, 0xFF, 0x00, 0, 0, 0, 0xA5, 0x79, 0x20, bytes([flt])))

    # ---------- join
    def join(self, timeout=60.0, reason="first join", filters=(1, 0)):
        self.say("---- JOIN (%s): broadcasting discovery like the real air handler" % reason)
        self.joined = False
        t_first = time.perf_counter()
        i = 0
        while time.perf_counter() - t_first < timeout:
            self.discovery(filters[i % len(filters)])
            i += 1
            f = self.get(2.9)
            if f is None:
                continue
            if not (f.mt == 0xF9 and f.cls == 0x20 and f.src == 0x00):
                self.say("ignoring %s while waiting for discovery reply" % hexs(f.d), "WARN")
                continue
            p = f.payload
            ms = self.latency("discovery reply (slot delay)", f, check=False)
            if len(p) != 18 or p[0] != 0x01 or p[1] != 0x00:
                self.fail("discovery reply", "bad payload %s" % hexs(p))
                continue
            mac, sess = p[2:10], p[10:18]
            if sess[0] != 0x01 or sess == bytes(8):
                self.fail("discovery reply", "bad session %s" % hexs(sess))
            if self.a.expect_mac and mac != bytes.fromhex(self.a.expect_mac):
                self.fail("discovery reply", "MAC %s, expected %s" % (hexs(mac), self.a.expect_mac))
            self.say("discovery reply after %.0f ms: MAC %s session %s" % (ms, hexs(mac), hexs(sess)))
            time.sleep(0.15)
            self.send(build(0x00, 0xFF, 0x00, 0, 0, 0, 0xA5, 0x7A, 0x20,
                            bytes([0x01, 0x02]) + mac + sess + b"\x01"), gap_after_rx=0.15)
            f = self.get(1.5)
            if f is None or f.mt != 0xFA:
                self.fail("set address", "no Set Address ACK (got %s)" % (hexs(f.d) if f else "nothing"))
                continue
            self.latency("set-address ack", f)
            if f.payload != bytes([0x01, 0x02]) + mac + sess + b"\x01":
                self.fail("set address", "ACK payload is not an echo: %s" % hexs(f.payload))
            self.node_addr, self.node_mac, self.node_session = 0x01, mac, None
            self.joined = True
            self.ctl_fresh = set(CONTROL)   # a (re)joined thermostat may not know what the equipment is doing
            took = time.perf_counter() - t_first
            self.join_times.append(took)
            self.say("thermostat accepted address 01 after %.1f s" % took)
            break
        else:
            self.fail("joins in 10 s", "thermostat did not join within %.0f s" % timeout)
            return False
        # first poll: session must have changed
        old = sess
        self.poll(1)
        f = self.get(1.0)
        if f is None or f.cls != 0xA0:
            self.fail("join sequence", "no ACK to first poll")
        else:
            self.latency("poll ack", f)
            self.node_session = f.payload[9:17]
            if self.node_session == old:
                self.say("note: session did not change after Set Address (CTK02 changes it)", "WARN")
        ok = self.init_sequence()
        if took > 10 and reason != "thermostat came back":
            self.fail("joins in 10 s", "took %.1f s" % took)
        return ok

    def request_reply(self, mt, hdr, nt, payload, expect_mt, expect_payload, label):
        """Data frame to the thermostat -> its ACK now -> its reply on the next poll -> our ACK."""
        self.send(build(self.node_addr, 0xFF, 0x02, hdr[0], hdr[1], hdr[2], nt, mt, 0x20, payload))
        f = self.get(1.0)
        if f is None or f.cls != 0xA0 or f.mt != mt or f.hdr != bytes(hdr):
            self.fail("ACKs data", "%s: expected ACK echoing header %s mt %02X, got %s"
                      % (label, hexs(hdr), mt, hexs(f.d) if f else "nothing"))
            return False
        self.latency("data ack", f)
        for _ in range(3):
            self.poll(self.node_addr)
            f = self.get(1.0)
            if f is None:
                self.fail("answers polls", "%s: no answer to poll" % label)
                continue
            self.latency("poll reply", f)
            if f.cls == 0x20 and f.mt == expect_mt:
                if expect_payload is not None and f.payload != expect_payload:
                    self.fail("reply contents", "%s: got %s" % (label, hexs(f.payload)))
                if f.hdr != bytes(hdr):
                    self.fail("reply contents", "%s: header %s, expected %s" % (label, hexs(f.hdr), hexs(hdr)))
                self.ack_to_node(f)
                self.st.count["join replies ok"] += 1
                return True
            if f.cls == 0x20:
                self.handle_node_data(f)
        self.fail("reply contents", "%s: no %02X reply within 3 polls" % (label, expect_mt))
        return False

    def init_sequence(self):
        mac, ok = self.node_mac, True
        ok &= self.request_reply(0x7B, (0, 0, 0), 0xA5, b"", 0xFB, b"\x01" + mac + (self.node_session or b""),
                                 "get node ID")
        ok &= self.request_reply(0x14, (0, 0, 0), 0xA5, NODE_LIST_1, 0x94, NODE_LIST_1, "node list")
        ok &= self.request_reply(0x05, (2, 1, 0), 0x03, bytes.fromhex("03000000"), 0x85, b"\xAC\x06", "msg 05 (AH)")
        ok &= self.request_reply(0x7D, (0, 0, 0), 0xA5, AH_SECTOR, 0xFD, AH_SECTOR, "air handler sector")
        ok &= self.request_reply(0x7D, (0, 0, 0), 0xA5, HP_SECTOR, 0xFD, HP_SECTOR, "heat pump sector")
        ok &= self.request_reply(0x14, (0, 0, 0), 0xA5, NODE_LIST_2, 0x94, NODE_LIST_2, "node list 2")
        ok &= self.request_reply(0x05, (2, 1, 0), 0x05, bytes.fromhex("05000000"), 0x85, b"\xAC\x06", "msg 05 (HP)")
        self.say("join sequence %s" % ("complete" if ok else "had errors"))
        return ok

    # ---------- thermostat's own requests
    def handle_control(self, f):
        self.ack_to_node(f)
        d = control_demand(f)
        if d is None:
            return
        cmd = f.payload[0]
        name = CONTROL[cmd][3]
        now = time.perf_counter()
        prev = self.ctl.get(cmd, (0, now))[0]
        self.st.count["control frames"] += 1
        if d != prev or cmd not in self.ctl:
            self.st.count["control changes"] += 1
            line = "CONTROL %-11s %5.1f%% -> %5.1f%%" % (name, prev / 2, d / 2)
            self.say(line)
            self.timeline.append("[%8.1f s] %s" % (self.t(), line))
            fresh = cmd in getattr(self, "ctl_fresh", set())
            if prev == 0x78 and d == 0 and cmd in (0x64, 0x65, 0x67) and not fresh:
                self.fail("control rules", "%s went from stage 2 straight to off (no step-down)" % name)
        else:
            self.st.count["control refreshes"] += 1
            gap = now - self.ctl[cmd][1]
            self.st.lat["control refresh interval (s)"].append(gap * 1000.0 / 1000.0)
        self.ctl[cmd] = (d, now)
        getattr(self, "ctl_fresh", set()).discard(cmd)
        self.refresh_warned.discard(cmd)
        if self.ctl.get(0x64, (0, 0))[0] and self.ctl.get(0x67, (0, 0))[0]:
            self.fail("control rules", "HEAT and BACKUP HEAT both on at the same time (no clean handover)")
        heat = self.ctl.get(0x64, (0, 0))[0] or self.ctl.get(0x67, (0, 0))[0]
        if heat and self.ctl.get(0x65, (0, 0))[0]:
            self.fail("control rules", "HEAT and COOL both on at the same time")
        if CONTROL[cmd][4]:   # the heat pump echoes it back through the air handler, like the real system
            reply = build(self.node_addr, 0xFF, 0x02, f.hdr[0], f.hdr[1], f.hdr[2], 0x05, 0x83, 0x20, f.payload)
            self.pending_answers.append((now + 0.4, reply))

    def check_control_refresh(self):
        now = time.perf_counter()
        for cmd, (d, t) in self.ctl.items():
            if d and now - t > self.a.refresh_limit and cmd not in self.refresh_warned:
                self.refresh_warned.add(cmd)
                self.fail("control rules", "%s at %.1f%% not refreshed for %.0f s (equipment would drop it)"
                          % (CONTROL[cmd][3], d / 2, now - t))

    def handle_node_data(self, f):
        if f.mt == 0x03 and (self.a.control or control_demand(f) == 0):
            self.handle_control(f)
        elif f.mt in (0x01, 0x02, 0x07) and f.hdr[0] == 0x02:
            self.ack_to_node(f)
            key = (f.mt, f.hdr[1])
            self.st.count["read-only requests"] += 1
            if key in ANSWERS:
                reply = build(self.node_addr, 0xFF, 0x02, f.hdr[0], f.hdr[1], f.hdr[2], f.hdr[1], f.mt | 0x80,
                              0x20, ANSWERS[key])
                self.pending_answers.append((time.perf_counter() + 0.25, reply))
            else:
                self.say("no canned answer for %s to node type %02X" % (mt_name(f.mt), f.hdr[1]), "WARN")
        else:
            self.fail("allowed messages", "unexpected data frame %s" % hexs(f.d))
            self.ack_to_node(f)

    def send_pending_answers(self):
        now = time.perf_counter()
        for item in list(self.pending_answers):
            if item[0] <= now:
                self.pending_answers.remove(item)
                self.send(item[1])
                f = self.get(1.0)
                if f is None or f.cls != 0xA0 or f.mt != item[1][7]:
                    self.fail("ACKs data", "answer %02X not ACKed (got %s)" % (item[1][7], hexs(f.d) if f else "nothing"))
                else:
                    self.latency("data ack", f)
                    self.st.count["answers ACKed"] += 1

    # ---------- steady state
    def poll_cycle(self, chaos):
        if chaos and random.random() < 0.03:
            return self.chaos_bad_checksum()
        if chaos and random.random() < 0.02:
            return self.chaos_junk()
        if chaos and random.random() < 0.02:
            return self.chaos_duplicate()
        self.poll(self.node_addr)
        self.st.count["polls"] += 1
        f = self.get(1.0)
        if f is None:
            self.st.count["unanswered polls"] += 1
            self.missed += 1
            if self.a.allow_dropouts:
                self.say("no answer to poll (%d in a row)" % self.missed, "WARN")
            else:
                self.fail("zero unanswered polls", "no answer to poll")
            if self.missed >= 3:     # the real air handler gives up on a node too
                self.say("thermostat lost after 3 unanswered polls; searching for it again")
                self.st.count["dropouts"] += 1
                self.joined = False
                self.node_session = None
                if self.join(timeout=120, reason="thermostat came back"):
                    self.st.count["rejoins after dropout"] += 1
                self.missed = 0
            return
        self.missed = 0
        self.latency("poll reply", f)
        if f.cls == 0xA0:
            if f.mt != 0x00 or f.hdr != b"\x00\x00\x00":
                self.fail("ACK format", "poll ACK with mt %02X hdr %s" % (f.mt, hexs(f.hdr)))
            return
        if f.mt in (0x01, 0x02, 0x07, 0x03):
            if chaos and random.random() < 0.15:
                self.say("chaos: not ACKing thermostat's %s; it must send it again" % mt_name(f.mt))
                self.st.count["chaos: withheld ACK"] += 1
                self.withheld = f.d
                return
            if self.withheld == f.d:
                self.say("thermostat resent its request after missing ACK - good")
                self.st.count["chaos: resend seen"] += 1
                self.withheld = None
            self.handle_node_data(f)
        elif f.mt in (0xFB, 0x94, 0x85, 0xFD):
            self.ack_to_node(f)   # a late join reply; fine
        else:
            self.handle_node_data(f)

    def chaos_bad_checksum(self):
        fr = bytearray(build(self.node_addr, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x00, 0xA0, b"\x00\x00\x00" + self.coord_id))
        fr[-1] ^= 0x5A
        self.send(bytes(fr))
        self.st.count["chaos: corrupted polls"] += 1
        for f in self.drain(0.4):
            self.fail("ignores bad frames", "answered a poll with a bad checksum: %s" % hexs(f.d))

    def chaos_junk(self):
        self.send(bytes(random.randrange(256) for _ in range(random.randrange(3, 40))))
        self.st.count["chaos: junk bursts"] += 1
        for f in self.drain(0.3):
            self.fail("ignores bad frames", "transmitted after junk: %s" % hexs(f.d))

    def chaos_duplicate(self):
        """Same node-list twice (as if our ACK was lost): two ACKs, ONE reply."""
        fr = build(self.node_addr, 0xFF, 0x02, 0, 0, 0, 0xA5, 0x14, 0x20, NODE_LIST_2)
        acks = 0
        for _ in range(2):
            self.send(fr)
            f = self.get(1.0)
            if f is not None and f.cls == 0xA0 and f.mt == 0x14:
                acks += 1
                self.latency("data ack", f)
        replies = 0
        for _ in range(3):
            self.poll(self.node_addr)
            f = self.get(1.0)
            if f is None:
                self.fail("answers polls", "no answer to poll after duplicate")
                continue
            if f.cls == 0x20 and f.mt == 0x94:
                replies += 1
                self.ack_to_node(f)
            elif f.cls == 0x20:
                self.handle_node_data(f)
        self.st.count["chaos: duplicates"] += 1
        if acks != 2 or replies != 1:
            self.fail("duplicate handling", "duplicate node list gave %d ACKs and %d replies (want 2 and 1)"
                      % (acks, replies))

    # ---------- disruption tests
    def reboot_test(self):
        self.say("---- AIR HANDLER REBOOT TEST: 5 s silence, new session, search for a thermostat")
        time.sleep(5)
        self.new_coord_session()
        self.joined = False
        self.node_session = None
        self.ctl = {}               # a rebooted air handler has forgotten every demand
        self.join(timeout=60, reason="after air handler reboot")

    def silence_test(self):
        self.say("---- SILENCE TEST: no polls for 35 s; the thermostat should give up its address")
        t_end = time.perf_counter() + 35
        while time.perf_counter() < t_end:
            for f in self.drain(0.5):
                self.fail("stays quiet", "transmitted while not polled: %s" % hexs(f.d))
        self.joined = False
        self.node_session = None
        self.ctl = {}
        # filter 0 discovery: a node that kept its address would stay silent and fail here
        self.join(timeout=30, reason="after 35 s without polls", filters=(0,))

    # ---------- main
    def summary(self, final=False):
        s = self.st
        self.say("=" * 70)
        self.say("SUMMARY after %.1f min   (echoed frames ignored: %d, junk bytes: %d, bad checksums: %d)"
                 % (self.t() / 60, self.echoes, self.dec.junk, self.dec.bad))
        for k, v in sorted(s.count.items()):
            self.say("  %-32s %d" % (k, v))
        for k, v in sorted(s.lat.items()):
            vs = sorted(v)
            p99 = vs[min(len(vs) - 1, int(len(vs) * 0.99))]
            self.say("  %-32s n=%-5d min=%6.1f avg=%6.1f p99=%6.1f max=%6.1f %s"
                     % (k, len(v), vs[0], statistics.mean(v), p99, vs[-1], "s" if "(s)" in k else "ms"))
        if self.join_times:
            self.say("  join times (s): " + ", ".join("%.1f" % x for x in self.join_times))
        if self.timeline:
            self.say("  control timeline:")
            for line in self.timeline:
                self.say("    " + line)
        if final:
            self.verdict()

    def verdict(self):
        s = self.st
        polls = s.lat.get("poll reply", [])
        acks = polls + s.lat.get("data ack", [])
        in_window = sum(1 for x in acks if 95 <= x <= 160)
        rows = [
            ("Joins within 10 s", bool(self.join_times) and not s.fail["joins in 10 s"]),
            ("Join sequence replies correct", s.count["join replies ok"] >= 7 and not s.fail["reply contents"]),
            ("Rejoined after every dropout" if self.a.allow_dropouts else "Zero unanswered polls",
             s.count["rejoins after dropout"] == s.count["dropouts"] if self.a.allow_dropouts else
             (s.count["polls"] > 0 and s.count["unanswered polls"] == 0 and not s.fail["answers polls"])),
            ("Replies 100-150 ms (>=99%%, +-10 ms PC jitter)", bool(acks) and in_window >= 0.99 * len(acks)),
            ("Every data frame ACKed", not s.fail["ACKs data"]),
            ("ACKs carry correct MAC/session", not s.fail["ACK format"]),
            ("Control frames valid, refreshed, interlocked" if self.a.control else "Never sends a control command",
             not s.fail["control rules"] if self.a.control else not s.fail["NO CONTROL COMMANDS"]),
            ("Only allowed message types", not s.fail["allowed messages"] and not s.fail["node type"]),
            ("Quiet when not addressed", not s.fail["stays quiet"]),
            ("Ignores corrupted frames", not s.fail["ignores bad frames"]),
            ("Duplicate request handling", not s.fail["duplicate handling"]),
            ("Correct addressing", not s.fail["addressing"]),
        ]
        self.say("=" * 70)
        allok = True
        for name, ok in rows:
            allok &= ok
            self.say("  %-50s %s" % (name, "PASS" if ok else "FAIL"))
        self.say("  OVERALL: %s   (log: %s)" % ("PASS" if allok else "FAIL", self.a.log))

    def keys(self):
        if os.name != "nt":
            return None
        import msvcrt
        if msvcrt.kbhit():
            return msvcrt.getwch().lower()
        return None

    def run(self):
        a = self.a
        self.say("fake air handler on %s, log file %s" % (a.port, a.log))
        if not self.join(timeout=a.join_timeout):
            self.summary(final=True)
            return
        t_end = time.perf_counter() + a.minutes * 60
        next_disc = next_sector = next_summary = time.perf_counter()
        next_sector += 60
        next_summary += 300
        reboot_at = time.perf_counter() + (a.minutes * 60) / 3 if a.reboot_test else None
        silence_at = time.perf_counter() + (a.minutes * 60) * 2 / 3 if a.silence_test else None
        while time.perf_counter() < t_end:
            k = self.keys()
            if k == "q":
                break
            if k == "s":
                self.summary()
            if k == "r" or (reboot_at and time.perf_counter() > reboot_at):
                reboot_at = None
                self.reboot_test()
            if k == "x" or (silence_at and time.perf_counter() > silence_at):
                silence_at = None
                self.silence_test()
            self.poll_cycle(a.chaos)
            self.send_pending_answers()
            if a.control:
                self.check_control_refresh()
            self.fake_heat_pump_cycle()
            now = time.perf_counter()
            if now >= next_disc:            # filter-0 discovery: a joined thermostat must ignore it
                next_disc = now + 3.4
                self.discovery(0)
                for f in self.drain(2.6 if random.random() < 0.1 else 0.3):
                    if f.mt == 0xF9:
                        self.fail("stays quiet", "joined thermostat answered a discovery broadcast")
            if now >= next_sector:          # the real air handler re-sends these periodically
                next_sector = now + 60
                self.request_reply(0x7D, (0, 0, 0), 0xA5, AH_SECTOR, 0xFD, AH_SECTOR, "air handler sector")
                self.request_reply(0x05, (2, 1, 0), 0x03, bytes.fromhex("03000000"), 0x85, b"\xAC\x06", "msg 05")
            if now >= next_summary:
                next_summary = now + 300
                self.summary()
            time.sleep(max(0.0, 0.72 - 0.5))
        self.running = False
        self.summary(final=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", help="COM port of the USB RS-485 adapter, e.g. COM5")
    ap.add_argument("--minutes", type=float, default=10, help="steady-state run time after joining (default 10)")
    ap.add_argument("--chaos", action="store_true", help="inject corrupted frames, junk, withheld ACKs, duplicates")
    ap.add_argument("--reboot-test", action="store_true", help="simulate an air handler reboot 1/3 of the way in")
    ap.add_argument("--silence-test", action="store_true", help="stop polling for 35 s 2/3 of the way in")
    ap.add_argument("--allow-dropouts", action="store_true",
                    help="for power-cycle tests: unanswered polls are expected; check that it rejoins every time")
    ap.add_argument("--control", action="store_true",
                    help="control test: accept heat/cool/fan commands, check format, refresh, step-down, interlock")
    ap.add_argument("--refresh-limit", type=float, default=360,
                    help="seconds a non-zero demand may go without a refresh (equipment timeout, default 360)")
    ap.add_argument("--expect-mac", help="16 hex digits the thermostat should report, e.g. 0000A0B1C2D3E4F5")
    ap.add_argument("--join-timeout", type=float, default=120, help="seconds to wait for the first join")
    ap.add_argument("--outdoor", type=float, default=55.9, help="outdoor temperature the heat pump reports, F")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--log", default=None)
    a = ap.parse_args()
    if a.expect_mac:
        a.expect_mac = a.expect_mac.replace(" ", "").replace(":", "")
    random.seed(a.seed)
    if not a.log:
        a.log = "bench_%s.log" % datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    ANSWERS[(0x07, 0x05)] = outdoor_payload(a.outdoor)
    threading.Thread(target=console, daemon=True).start()
    print("Type while running:  o 50  (outdoor 50 F)  |  af 0B / hf 03 (fault, hex)  |  clear")
    b = Bench(a)
    try:
        b.run()
    except KeyboardInterrupt:
        b.running = False
        b.summary(final=True)


if __name__ == "__main__":
    main()
