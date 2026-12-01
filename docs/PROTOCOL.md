# ComfortNet / ClimateTalk protocol notes

These notes come from the public ClimateTalk 2.0 specification and from receive-only captures on a Goodman MBVC2000AA-1AD air handler, a DSZC180361AE heat pump and a CTK02AA thermostat. Where the captures and the spec disagree, the captures win, because they show what this equipment actually does.

Hex bytes are written `AA BB`. Percentages are encoded as **demand × 2** (0–200 = 0–100 % in 0.5 % steps).

## Physical layer

- **RS-485, 9600 baud, 8N1**, on terminals **1 (A+)** and **2 (B−)**. **R / C** carry 24 VAC power.
- The equipment terminates the bus. Leave your RS-485 module's 120 Ω terminator **off** on a real system, and on only for a two-device bench setup.
- Half duplex. Every device waits at least **100 ms** of bus silence before replying. The air handler and heat pump reply at ~105 ms; the CTK02 replies anywhere from 107 to 460 ms.

## Frame format

```
 0    1    2       3      4  5     6          7     8       9     10 … 10+len-1   last 2
dst  src  subnet  send   send     source     msg   packet  len   payload          checksum
                  method params   node type  type  number
```

Example, the thermostat (01) asking the air handler (FF) for its status:
`FF 01 02 02 03 00 01 02 20 00 FB 2E`.

- **Subnet** is `02` on every frame of this system.
- **Checksum:** a Fletcher-style sum starting at `a = 0xAA, b = 0`. For every byte of the frame, *including* the two checksum bytes: `a = (a + byte) % 255; b = (b + a) % 255`. The frame is valid when both end at 0.
- Replies set bit 7 of the message type: `02` get-status gives the reply `82`, and `03` control gives the ACK `83`.

## Addresses and node types

| Address | Device | Node type |
|---|---|---|
| `FF` | Air handler: the bus **coordinator** | `03` |
| `01` | Thermostat | `01` |
| `02` | Heat pump | `05` |
| `00` | Unaddressed / broadcast | |

The air handler hands out addresses. It holds `01` for the thermostat even while no thermostat is connected: it keeps polling `01` every ~10 s indefinitely.

## Joining (what the thermostat must answer)

Captured from the CTK02 at a cold start. The thermostat joins in about 3–4 s.

| Coordinator sends | Thermostat replies |
|---|---|
| Discovery `79` (broadcast, filter `01`) | `F9`: node type `01` + 8-byte MAC + 8-byte session ID |
| Set address `7A` (address `01`, subnet `02`, echoes the ID) | `FA` echo, then **generate a new session ID** and use the new address |
| Get node ID `7B` | `FB` with MAC + session |
| Node list `14` (e.g. `03 01 05 …`) | `94` echo of the same payload |
| Message `05` (`03 00 00 00`, or `05 00 00 00` relayed from the heat pump) | `85` with payload `AC 06` |
| Shared data `10` / shared-data sector `7D` (model and serial blocks, up to 173 bytes) | `90` / `FD` echo of the same payload |
| Poll `00` (about every 0.7 s) | ACK, ~105 ms after the poll ends |

After joining, the CTK02:
1. asks for the air handler's status (`02`) and config (`01`), and the heat pump's config;
2. sends **DEHUMIDIFY 0 %** and **FAN manual 0 %**;
3. from then on, asks the heat pump for its sensor data (`07`, which includes outdoor temperature) about every 60 s.

Requests to the heat pump go thermostat → `FF` → `02` and come back the same way: the air handler relays them.

## Control commands (message type `03`)

Payload: `<command> 00 <refresh> <demand> [extra]`

| Command | Meaning |
|---|---|
| `62` | Dehumidify |
| `63` | Humidify |
| `64` | Heat (heat pump) |
| `65` | Cool |
| `66` | Fan: `66 00 <refresh> <fan mode> <demand> [rate]` |
| `67` | Back-up / emergency heat (strips) |
| `68` / `69` | Defrost heat / aux heat |

- **Refresh byte `60` = 6 minutes**: high nibble in minutes, low nibble in 1/16 minute. If a demand isn't re-sent within that time, the equipment drops it. The CTK02 re-sends every **5 minutes** and restarts the timer after each change. This is the built-in failsafe: if the thermostat dies, heating and cooling stop within 6 minutes.
- **Two-stage values:** `3C` = 30 % = **stage 1**, `78` = 60 % = **stage 2**.
  - On this heat pump, heat 30 % gives compressor 50 % / blower 850 CFM, and 60 % gives compressor 100 % / 1250 CFM.
- **Changes are sent immediately.** Shutting off **steps down** through the stages, about 3 s apart: `78 → 3C → 00`.
- Heat and cool are never sent non-zero at the same time.
- The heat pump **echoes** control commands back to the thermostat (via the air handler). That echo confirms the command arrived.
- **Fan modes** in `66`: `00` manual (thermostat), `01` cool, `02` heat, `03` aux, `04` emergency, `05` defrost.
  - The thermostat only sends **manual** fan (25 / 50 / 75 % gives 500 / 1000 / 1500 CFM on a 2000 CFM air handler).
  - **During a heat or cool call the heat pump sets the blower itself.** It sends its own `66` commands to the air handler: heat stage 1 `55` (42.5 %, 850 CFM), stage 2 `7D` (62.5 %, 1250 CFM), post-run `2A` (21 %, 420 CFM) for about a minute.
  - During emergency heat the air handler runs its own 60 % / 1200 CFM.

Examples:
```
65 00 60 3C        cool stage 1
64 00 60 78        heat stage 2
66 00 60 00 64     fan manual 50 %
67 00 60 3C        emergency heat 30 %   (the strips on this system are a single ~10 kW step either way)
62 00 60 C8        dehumidify 100 %
```

## Dehumidify

Confirmed live with the CTK02 (cool stage 1, outdoor ~62 °F):

| Thermostat dehumidify | Heat pump → air handler fan | Airflow |
|---|---|---|
| `62 00 60 C8` (100 %) | `66 00 60 01 48 0F` (cool, 36 %) | **720 CFM** |
| `62 00 60 00` (0 %) | `66 00 60 01 55 0F` (cool, 42.5 %) | **850 CFM** |

- 720 / 850 = 85 %: the reduced airflow the manual gives for cooling with dehumidify. The change applied at the heat pump's next fan update, about 75 s later.
- **The heat pump does the reduction.** The air handler's status bytes for dehumidify demand/actual stayed at 0 % throughout. To tell whether it's working, watch the heat pump's fan request or the CFM.
- In cool mode the CTK02 sends dehumidify **before** the cool call (about 30 s ahead), refreshes both every 5 minutes, and sends dehumidify even between cooling runs. In heat mode it also sends 80–90 %, which the equipment ignores.
- Equipment settings: the heat pump's **Cool Set-Up → DEHUM = ON**, set from the thermostat's installer menu (see the user menu below). Air handler DIP S7 appears to matter only in legacy 24 V mode: flipping it changed nothing on the bus.
- Turning the heat pump's DEHUM menu off in the middle of a call did not change airflow in that call.

## Status replies (`82`)

Payload starts with `00 <length>`, then the data bytes.

**Air handler (node type `03`, 20 bytes):**

| Byte | Field |
|---|---|
| 0 / 1 | Critical / minor fault code |
| 2 | Heat demand |
| 3 | Fan mode (see above) |
| 4 / 5 / 6 | Fan demand ×2 / fan rate / fan delay |
| 7 / 8 / 9 | Defrost / emergency heat / aux heat demand |
| 10 / 11 | Humidify / dehumidify demand |
| 12–13 | **Airflow, CFM** (16-bit little-endian, e.g. `52 03` = 850) |
| 14 / 15 | Heat actual / fan actual |
| 16 / 17 | Fan rate actual / fan delay remaining |
| 18 / 19 | Humidify / dehumidify actual |

**Heat pump (node type `05`, 12 bytes):**
- 0 / 1: critical / minor fault
- 2 / 3: heat / cool demand
- 4: dehumidify demand
- 5 / 6: heat / cool actual
- 7: defrost
- 8 / 9 / 10: fan demand / rate / delay
- 11: dehumidify actual

The heat pump's status is only polled at some times. During cooling the heat pump polls the air handler instead, so heat-pump values can go stale.

## Outdoor temperature (sensor reply `87` from the heat pump)

Bytes 2–3 of the payload are a 16-bit little-endian value:
- bit 15 = valid;
- bit 14 = negative;
- bits 13–4 = whole °F;
- bits 3–0 = sixteenths.

Example: `00 02 47 83` → `0x8347` → 52 + 7/16 = **52.4 °F**.

The sensor sits on the outdoor unit and reads high in direct sun, by as much as 20 °F in the morning.

## Config replies (`81`)

- **Air handler** `00 08 F0 20 02 00 09 01 D0 07`:
  - variable-speed fan;
  - heat stages `20`;
  - blower size `09`;
  - **max airflow `07D0` = 2000 CFM**.
- **Heat pump** `00 05 02 22 02 01 06 …`:
  - 2 fan speeds;
  - **2 heat / 2 cool stages** (`22`);
  - dehumidify capable;
  - **tonnage `06` = 3.0 tons** (half-ton units).

## User menu (`41` get / `42` set)

The thermostat's installer menus for equipment settings are read and written over the bus. Example, the heat pump's Cool Set-Up page:

- **Get** `41`: `01 06 00 00 00 F0`. The reply `C1` (163 bytes) is the whole page as text.
  - Option markers: `E8` = selected, `E0` = not selected, `E5` = start of an item.
  - `01 00 00 00 00 F0` returns the list of menus.
- **Set** `42`: `01 06 05 55 00 <option> AA`, where the option is a 1-based index.
  - For DEHUM: `01` = ON, `02` = OFF.
  - The heat pump answers `C2` (echo + `06`), and the thermostat reads the page back about 10 s later.

```
CL SETUP
CL TRM : -10% -8% -6% -4% -2% [0%] 2% 4% 6% 8% 10%
CL PRFL: A B C [D]
CL ON  : [5] 10 20 30
CL OFF : [30] 60 90 120
DEHUM  : [ON] OFF
```

This firmware never writes equipment menus. Reading them is safe.

## Behaviour without a thermostat

- With no thermostat, the system **runs nothing**: there is no fallback heat, matching the spec, where freeze protection is listed as "future".
- The air handler stays coordinator, keeps discovery running, and keeps polling address `01`.
- A thermostat can join at any time and will be given `01` again.

## Timing reference (this system)

| Item | Value |
|---|---|
| Poll interval to the thermostat | ~0.7 s; ~3 s gap after each discovery broadcast (every ~6 s) |
| Reply turnaround | Equipment 104.8–105.2 ms; this firmware 105 ms; CTK02 107–463 ms |
| Unanswered-poll limit (spec) | 3 s |
| Demand refresh | every 300 s (timeout 360 s) |
| Step-down gap | ~3 s per stage |
| Heat pump blower run-on after heat off | ~37 s at 420 CFM, then off |

## Equipment protections (from the manuals)

- Heat pump short-cycle fault (`03`): the last 4 cycles each under 3 minutes. The firmware's minimum run and off times are 5 minutes.
- Cooling is not approved below 55 °F outdoor without a low-ambient kit, hence the cooling lockout.
- Low 24 V fault below 18 VAC: keep the thermostat's power draw small (the Dial with its converter is well under 2 W).
