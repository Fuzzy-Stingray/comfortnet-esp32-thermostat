# Bring-up: from sniffing to running the house

Work through these stages in order. Each one is safe on its own and proves something before the next step puts more at stake. Keep the original thermostat nearby the whole time.

## Your three ways to stop it

Know these before you put the Dial on a live system:

1. **Control enabled → OFF** in Home Assistant. Demands step down to 0 within a few seconds. This is the normal stop.
2. **Unplug or power off the Dial.** The equipment drops any call on its own within **6 minutes**, because every demand expires unless it's refreshed.
3. **Power off the air handler and outdoor unit**, reconnect the original thermostat, and power back up.

---

## Stage 1: Listen (receive-only sniffer)

Goal: see your bus and confirm your equipment behaves like the tested system.

1. Flash `sniffer/goodman-sniffer.yaml` to any ESP32 DevKit (`comfortnet_monitor.h` goes in the same folder).
2. Wire it as described in the file header:
   - module TXD → GPIO16, through the divider if the module runs on 5 V;
   - module **RXD tied to 3V3**, so the module can never transmit;
   - A+ → 1, B− → 2, alongside your thermostat;
   - 120R **OFF**;
   - ESP32 on USB power only, with **nothing on R or C**.
3. Check the logs:
   - **Bus bad frames: 0**;
   - addresses `FF` (air handler), `01` (thermostat), `02` (heat pump);
   - decoded status, outdoor temperature, and your thermostat's heat/cool commands.

If your system has other node types or addresses, stop here and open an issue with a log.

## Stage 2: Bench test (fake air handler, no real equipment)

Goal: prove that the thermostat joins, answers polls at ~105 ms, and sends correct commands, all on your desk.

You need a USB RS-485 adapter (for example a DSD TECH SH-U11), Python 3.8+ and `pip install pyserial`.

1. Wire the adapter's A/B to the Waveshare module's A+/B−, with the module's **120R ON** (only two devices on the bench). Power the Dial by USB.
2. Flash `thermostat/goodman-thermostat.yaml`. Leave **Control enabled OFF** for now.
3. Run the fake air handler:
   ```
   python tools/fake_air_handler.py COM5 --control --minutes 45
   ```
   Use your adapter's port, for example `/dev/ttyUSB0` on Linux. While it runs, you can type commands:
   - `o 50`: outdoor temperature 50 °F;
   - `af 0B` / `hf 03`: inject an air handler or heat pump fault;
   - `clear`: clear the faults.
4. Turn **Use simulated temperature ON** and set **Simulated room temperature**, then run through:

| # | Do this | Expect |
|---|---|---|
| A | Control enabled **ON** | `FAN 0%` and `DEHUMIDIFY 0%` once. Nothing else. |
| B | Heat, setpoint 70 °F, simulated room 68 | `HEAT 30%` first; `60%` about 60 s later (2 °F below); "Heat demand confirmed" follows. |
| C | Simulated room 69.5 | Drops back to 30 %. |
| D | Wait 5+ min | A refresh about every 300 s, and the fake reports no expired demand. |
| E | Simulated room 71 | Heat ends `60 → 30 → 0`, about 3 s apart. |
| F | Cool, setpoint 74, simulated room 77 | The changeover wait, then `COOL 30%`, then 60 %. Heat stays 0. |
| G | Fan Low / Medium / High / Auto | `FAN 25 / 50 / 75 / 0 %`. |
| H | Em Heat (tap mode until it shows) | `BACKUP HEAT` instead of `HEAT`. |
| I | Fake: `o 50` with Cool on | "no cool: 50°F out" on the Dial, and cool goes to 0. |
| J | Fake: `af 0B` | Red "AH FAULT 0B" on the Dial; "Equipment fault active" turns on. `clear` removes it. |
| K | During a call, Control enabled **OFF** | Demands step down to 0. Nothing non-zero afterwards. |
| L | During a call, restart the Dial | It rejoins and resends. No demand goes more than 6 min without a refresh. |

The fake prints **PASS / FAIL** for every check at the end. Turn **Use simulated temperature OFF** when you're done.

Host-side unit tests for the logic: `sh tests/run_tests.sh` (needs g++).

## Stage 3: Live (you present, about 1 hour)

1. Set the original thermostat to **Off** and wait for everything to stop. **Power off** the air handler and outdoor unit.
2. Remove the original thermostat. Connect the module's A+ → **1** and B− → **2**, with **120R OFF**. Power the Dial by USB for this test, with **nothing on R or C**.
3. Power the equipment back on. The Dial joins within seconds: **Joined network** turns on, and the screen stops showing "not connected".
4. With **Control enabled OFF**, wait 5 minutes:
   - outdoor temperature matches the weather;
   - polls are all answered;
   - drops = 0;
   - no equipment faults.
5. Turn Control enabled **ON**, then:
   - **Heat** above room temperature: HEAT 30 %, blower to stage-1 airflow (850 CFM on the tested system).
   - Wait about 5 min: the refresh is echoed by the heat pump.
   - Raise the setpoint 3 °F: stage 2 (60 %).
   - Lower the setpoint below room: `60 → 30 → 0`, and the blower runs on for about a minute, then stops.
   - Fan Low/Med/High: the CFM follows.
   - Control enabled **OFF** during a call: everything steps to 0.
6. Either leave it running, or put the original thermostat back. If anything looks wrong, use stop method 3 above.

## Stage 4: Final install

- 24 VAC power: **R → 1 A fuse → converter AC in**, **C → converter AC in**.
  - Converter set to **12 V DC**, measured *before* connecting, then wired to the Dial's green terminal (+ / −).
  - Never connect converter DC− or the Dial's ground to C.
- Mount everything in a low-voltage box. See [HARDWARE.md](HARDWARE.md) for sensor placement.
- After 24 hours in the box, compare room temperature and humidity against another sensor, and set **Room sensor calibration** and **Humidity calibration**.
- Check that the settings survive a restart. Settings are saved to flash about once a minute.

## Summer checks

- Cool stage 1/2.
- Cooling lockout (default 55 °F outdoor).
- **Dehumidify:**
  1. Turn the heat pump's **Cool Set-Up → DEHUM** ON from the original thermostat's installer menu before removing it.
  2. Set **Dehumidify target** below room humidity.
  3. In a stage-1 cool call, the "Blower request" should read **36 %** instead of 42.5 % (720 instead of 850 CFM on the tested system).
