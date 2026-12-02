# Goodman ComfortNet thermostat (ESPHome + M5Stack Dial)

A replacement **communicating thermostat** for Goodman / Amana / Daikin **ComfortNet** (ClimateTalk) systems. It runs on an M5Stack Dial (ESP32-S3) with ESPHome. It joins the 4-wire bus as the thermostat in place of the CTK02 (CTK03/CTK04 systems are probably similar but haven't been tested), and gives full local control from the Dial and from Home Assistant.

It speaks the same protocol as the original thermostat. Two-stage heat and cool, emergency heat, fan speeds and dehumidify all work as designed, and you get live equipment data: airflow, outdoor temperature, fault codes and staging.

> ## ⚠️ Read this first
> - **Unofficial.** Not affiliated with, endorsed by, or supported by Goodman, Amana, Daikin or the ClimateTalk Alliance. Product names are used only to describe compatibility.
> - **Use at your own risk.** This talks directly to your heating and cooling equipment. A mistake can leave a house without heat, cause short-cycling, or void a warranty. **Keep your original thermostat** so you can swap it back in minutes.
> - **Tested on one system only** (see [Tested equipment](#tested-equipment)). Other ComfortNet equipment will probably work, but it hasn't been tested.
> - Never put two thermostats on the bus at the same time.

## What it does

- **Two-stage heat and cool** exactly the way the CTK02 sends them: stage 1 = 30 %, stage 2 = 60 %, refreshed every 5 minutes, and stepped down 60 → 30 → 0 on the way off.
  - Every call starts in stage 1 for at least 60 s (adjustable).
  - Stage 2 comes on when the room is 2 °F off setpoint or after 30 minutes (both adjustable).
- **Emergency heat** as a mode on the Dial (Off › Heat › Em Heat › Cool) and as a switch in Home Assistant.
- **Fan:** Auto / Low / Medium / High (25 / 50 / 75 %).
- **Summer dehumidify.** In cool mode it asks the heat pump to dehumidify when room humidity is above target. The heat pump then runs the blower at 85 % airflow for a colder, drier coil. See [docs/PROTOCOL.md](docs/PROTOCOL.md#dehumidify).
- **Cooling lockout** below an outdoor temperature (default 55 °F, the heat pump manual's minimum without a low-ambient kit), using the heat pump's own outdoor sensor. It fails safe: cooling stays locked until a fresh outdoor reading arrives (about 30 s after joining), and locks again if no reading comes for 10 minutes.
- **Fault alerts:** air handler and heat pump fault codes are shown on the Dial and in Home Assistant.
- **Runs without Home Assistant.** The Dial's own temperature and humidity sensor (M5Stack ENV III) is the room sensor. Home Assistant is only for remote control and history.
- **Safety:**
  - a **Control enabled** master switch;
  - minimum run and off times of 5 minutes;
  - heating and cooling stop if the room sensor goes silent for 10 minutes;
  - the bench-only **Use simulated temperature** switch always starts OFF after a restart.
  - Every demand also expires in the equipment **6 minutes** after its last refresh, so if the Dial dies the system stops by itself.
- A **receive-only bus sniffer** (any ESP32) and a **fake air handler** (Python + USB RS-485 adapter) for safe bench testing.

## Repository layout

| Folder | What's in it |
|---|---|
| [`thermostat/`](thermostat/) | The thermostat firmware: ESPHome YAML for the M5Stack Dial, plus the C++ network, control and decode code |
| [`sniffer/`](sniffer/) | Receive-only bus monitor for an ESP32 DevKit. It can never transmit, so it's safe to leave on a live bus next to any thermostat |
| [`tools/fake_air_handler.py`](tools/fake_air_handler.py) | Plays the air handler (bus coordinator) over a USB RS-485 adapter, so you can test the thermostat on your desk |
| [`tests/`](tests/) | Host-side C++ unit tests for the firmware logic (`sh tests/run_tests.sh`) |
| [`home-assistant/`](home-assistant/) | A ready-made Home Assistant dashboard (built-in cards only) |
| [`docs/`](docs/) | [Protocol notes](docs/PROTOCOL.md), [hardware and wiring](docs/HARDWARE.md), [step-by-step bring-up](docs/BRINGUP.md) |

## Hardware (roughly $100)

- M5Stack Dial v1.1 (ESP32-S3, round touch screen, knob)
- M5Stack ENV III unit (SHT30 temperature/humidity), on Port A
- Waveshare **TTL TO RS485 (B)**: galvanically isolated, with automatic direction switching
- 24 VAC → DC converter (LM2596HV AC/DC buck module, set to **12 V** for the Dial's 6–36 V input)
- 1 A inline fuse on R, a 10 kΩ / 20 kΩ resistor divider, and a low-voltage wall box

Full parts list, wiring diagram and mounting notes: **[docs/HARDWARE.md](docs/HARDWARE.md)**.

![Wiring](docs/wiring.svg)

## Quick start

Do it in this order. Each step is safe on its own, and the full procedure is in [docs/BRINGUP.md](docs/BRINGUP.md).

1. **Listen first.** Flash `sniffer/goodman-sniffer.yaml` to any ESP32 and connect it next to your existing thermostat. Confirm you see clean frames, 0 bad frames, and your equipment's addresses.
2. **Bench test.** Run the thermostat firmware against `tools/fake_air_handler.py` on your desk. Nothing is connected to the real system.
3. **Go live.** Turn off power to the equipment, remove the original thermostat, connect the Dial, and power up. It joins in a few seconds. Turn **Control enabled** on, then try heat, cool and fan while watching the logs.
4. **Final install:** 24 V power through the fuse and converter, the wall box, and calibrating the room sensor.

### Flashing the thermostat

1. Copy everything in `thermostat/` into your ESPHome config folder (`/config/esphome/` in the Home Assistant add-on).
2. Copy `secrets.example.yaml` to `secrets.yaml`, or add its keys to your existing one: Wi-Fi, API encryption key, OTA password.
3. Install `goodman-thermostat.yaml` over USB the first time, then over the air.
4. In Home Assistant, **Control enabled** starts **OFF** on a fresh install. Nothing is sent to the equipment until you turn it on.

### Home Assistant dashboard

Create a new dashboard, open the **Raw configuration editor**, and paste [`home-assistant/thermostat-dashboard.yaml`](home-assistant/thermostat-dashboard.yaml). Entity IDs assume the device name "Goodman Dial". If you assigned the device to an area, Home Assistant may add the area to the IDs (for example `living_room_goodman_dial_…`). If so, find/replace the prefix.

## Tested equipment

| Role | Model |
|---|---|
| Heat pump (address 02) | Goodman **DSZC180361AE** (3-ton, two-stage, ComfortNet) |
| Air handler (bus coordinator, FF) | Goodman **MBVC2000AA-1AD** (variable speed, 2000 CFM, 10 kW strips) |
| Original thermostat | Goodman **CTK02AA** |

Verified live:
- heat stage 1 and 2, with 850 / 1250 CFM;
- emergency heat;
- fan Low/Med/High at 500 / 1000 / 1500 CFM;
- the cooling lockout;
- stopping the system with Control enabled turned off mid-call;
- re-joining after a power loss;
- more than 24 hours as the only thermostat in the house: 70,000+ polls, every one answered, with zero drops or resends.

If you try it on other equipment, please open an issue with your models and a sniffer log. That's the best way to grow the compatibility list.

## Known limits

- **Fault codes are shown as raw hex** (for example `AH FAULT 0B`). They aren't mapped to names yet; see the equipment manual. PRs with captures of real faults are welcome.
- **Cooling hasn't had a full live run from the Dial yet** (tested on the bench, and the live cooling lockout works). The cool command format was confirmed from CTK02 captures; summer will tell.
- **The Dial's dehumidify feature hasn't had a summer run yet.** The bus behaviour was confirmed with the CTK02 (dehumidify 100 % → heat pump asks for 85 % airflow), and the Dial sends the same command, but it still needs a real cooling season.
- Room sensor calibration depends on where and how the Dial is mounted. Compare it against another sensor after 24 hours in the wall box.
- No humidifier, ventilator, zoning or outdoor-air control.
- Two-stage equipment only. Variable-capacity (inverter) systems take other demand values and haven't been tested.

## How it was built

The protocol was learned from the public **ClimateTalk 2.0 specification** and from many hours of receive-only captures of the CTK02 talking to this equipment. The firmware reproduces the CTK02's behaviour on the bus byte for byte. What was learned is in **[docs/PROTOCOL.md](docs/PROTOCOL.md)**, including several things not documented elsewhere: the CTK02's join script, staging values, how dehumidify actually works, and the user-menu messages.

Thanks to these projects, which were invaluable references:
- [esphome-comfortnet](https://github.com/esphome-comfortnet/esphome-comfortnet): ESPHome ComfortNet gateway (status decoding, bus timing)
- [kdschlosser/ClimateTalk](https://github.com/kdschlosser/ClimateTalk): Python ClimateTalk decoders (payload layouts)
- [kpishere/Net485](https://github.com/kpishere/Net485): ClimateTalk network stack and bus logs
- [vesuvisian/radish](https://github.com/vesuvisian/radish): ESPHome AutoNet client, and an archive of the ClimateTalk spec
- The [Home Assistant community thread](https://community.home-assistant.io/t/local-comfortnet-hvac-monitoring-via-esp32/821948) on local ComfortNet monitoring

The ClimateTalk specification is free for non-commercial use. This project is non-commercial.

## License

[MIT](LICENSE)
