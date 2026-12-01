# Hardware and wiring

## Parts

| Part | Notes |
|---|---|
| **M5Stack Dial v1.1** (K130-V11, ESP32-S3) | Round 1.28" touch screen, knob, button. Power input: green 2-pin terminal, **6–36 V DC** |
| **M5Stack ENV III** (SHT30 + QMP6988) | Room temperature/humidity on **Port A** (red Grove) |
| **Waveshare TTL TO RS485 (B)** | Galvanically isolated, automatic direction (no DE/RE pin), 3.3–5 V supply, 120R switch |
| **LM2596HV AC/DC buck module** | AC input through an on-board bridge rectifier (AC or DC, any polarity), adjustable output. Set to **12 V** |
| Inline fuse holder (5×20 mm) + **0.5–1 A fuse** | On R, before the converter |
| 10 kΩ + 20 kΩ resistors | Divider on the module's TXD (see below) |
| Grove (HY2.0-4P) to Dupont cable | Port B → RS-485 module |
| Low-voltage wall box / plate | A 3-gang plastic box fits everything. Keep it **low voltage only** |

For bench testing and sniffing: an ESP32 DevKit, a second RS-485 module, and a USB RS-485 adapter (for example DSD TECH SH-U11).

## Wiring

![Wiring diagram](wiring.svg)

### Thermostat terminals (from the air handler)

| Terminal | Goes to |
|---|---|
| **R** (24 VAC) | Fuse → converter AC input |
| **C** (24 VAC common) | Converter AC input (either screw) |
| **1** (data A) | RS-485 module **A+** |
| **2** (data B) | RS-485 module **B−** |

### Power

- Converter output **Vo+ → Dial green "+"**, **Vo− → Dial green "−"**.
- **Set the output to 12 V with a meter before connecting the Dial.**
  - An unadjusted board can output close to its input voltage (about 30 V+ from rectified 24 VAC).
  - You can set it on the bench with any DC adapter of **15 V or more**, such as a laptop charger. The converter can only step down, and the rectifier drops about 1.5 V.
  - Lock the adjuster with a dab of nail polish.
- **Never connect the converter's DC− (or any Dial ground) to C.** Because of the bridge rectifier, DC ground is not C. The isolated RS-485 module keeps the bus separate.
- The total draw is well under 2 W, far below a typical 40 VA transformer's capacity. The heat pump flags a low-24 V fault below 18 VAC.

### Port B → RS-485 module

| Dial Port B (Grove) | Wire colour (typical) | Module |
|---|---|---|
| 5 V | red | VCC |
| GND | black | GND |
| **GPIO2 (TX)** | white | **RXD** |
| **GPIO1 (RX)** | yellow | **TXD, through the divider** |

**Divider (required):** with the module powered from 5 V, its TXD output idles at about **4.8 V**, and the ESP32-S3 pins are **3.3 V only**.

```
module TXD ──[10 kΩ]──┬── GPIO1 (RX)
                      │
                   [20 kΩ]
                      │
                     GND
```

This gives about 3.2 V. Measure TXD to GND with the module powered before connecting it.

Wire colours vary between cables. Confirm with a meter: with the Dial running and nothing connected, GPIO2 (TX) idles at about 3.3 V.

**120R switch:** **OFF** on a real system (the equipment terminates the bus). **ON** only on a two-device bench.

### Port A → ENV III

Plug the ENV III into Port A with a Grove cable. No configuration is needed.

## Mounting and sensor placement

- **Keep the ENV III away from heat:** at the opposite end of the box from the converter, pressed against vent holes in the plate, and not directly behind the Dial.
- **Seal the back of the box** (duct-seal putty around the cable entry). Otherwise air from inside the wall (cold in winter, humid in summer) skews the readings.
- Wi-Fi works well through a plastic box. A metal box will weaken it.
- **Calibrate after 24 hours** in the final position. Compare against another sensor and set **Room sensor calibration** (°F) and **Humidity calibration** (%).
  - On the original build, the bare ENV III read about 3 °F high and 14 % RH high.

## Sniffer wiring (ESP32 DevKit, receive-only)

| Module | ESP32 DevKit |
|---|---|
| VCC | 5V (VIN), or 3V3 |
| GND | GND |
| TXD | GPIO16 (RX2), through the 10k/20k divider if VCC is 5 V |
| RXD | **3V3** (held high so the module can never transmit) |
| A+ / B− | Thermostat terminals 1 / 2, in parallel with the thermostat |

Power the ESP32 from USB only, with nothing on R or C. 120R OFF.
