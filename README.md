# Handheld mmWave radar

Two ESP32 units that show where people are in a room. A sensor unit tracks up to three moving people with a 24 GHz radar and sends their positions to a pocket touchscreen. A personal project by [Usmaan Aslam](https://github.com/flankyr), a Computer Engineering student at the University of Toronto.

<a href="https://flankyr.github.io/mmwave-radar-tracker/"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/demo-dark.webp"><img src="docs/img/demo-light.webp" alt="The live demo: two people walk around a room while the handheld tracks them, locks onto one, raises a proximity alert, then loses and regains the radio link"></picture></a>

**[Open the live demo](https://flankyr.github.io/mmwave-radar-tracker/).** It runs the real firmware of both units in your browser. Drag people around, tap the touchscreen, or lose a byte and watch it recover. The people and the sensor readings are simulated.

**Status:** both units worked together on the bench in 2026. The jumper wires were too thin and have since snapped, so the hardware is being rewired. Next is a Verilog version of the sensor interface.

## How it works

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/architecture-dark.svg"><img src="docs/img/architecture-light.svg" alt="HLK-LD2450 radar to ESP32 radar node over UART in 30-byte frames, then to the ESP32 touchscreen over ESP-NOW in 22-byte packets"></picture>

ESP-NOW connects the two ESP32s directly, so there is no router and either unit can start first. Both are compiled against [one packet definition](shared/RadarLink/radar_link.h), and the handheld rejects any other version.

## Problems worth reading about

| Problem | Solution |
|---|---|
| People swapped identities when someone left the room | Packets listed whoever was visible, so everyone moved up a place. They now keep the sensor's three slots, with a bitmask of the ones in use. |
| A lost UART byte shifts every byte after it | The [parser](radar-unit/include/ld2450.h) hunts for the header and checks the footer. It loses at most one or two frames, whichever byte goes missing. |
| People disappear behind furniture | A hidden person coasts as a ghost for 2.5 seconds, and gets their number back if they reappear nearby. |
| A full redraw takes 31 ms, nearly a whole frame | Only the areas that changed are redrawn, over a saved copy of the background. |
| The speaker amplifier was always off | The pin driven as a red LED was the amplifier's enable. The board isn't the one its listing suggests. |

## Results

| Check | Result | Where |
|---|---|---|
| Sensor frames decoded | 11 to 12 a second, none malformed | Hardware |
| Packets acknowledged | about 11 a second, none failed | Hardware |
| Full-screen redraw | 31 ms, from 61 ms at half the bus speed | Hardware |
| Position error after the Kalman filter | 117 mm RMS, from 170 mm | Simulation, 200 random walks |

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/walk-dark.svg"><img src="docs/img/walk-light.svg" alt="One simulated walk: scattered sensor readings, the filtered track, and the actual path"></picture>

*One simulated walk. The simulation assumes 120 mm of random error on each axis, which hasn't been checked against the real sensor.*

## The handheld

| | |
|---|---|
| <img src="docs/img/screen-tactical.png" alt="Locked onto track 1, showing range, closing speed, bearing and heading"><br>Locked onto one person | <img src="docs/img/screen-zone.png" alt="A zone drawn on the radar, with two people outside it"><br>A zone drawn on the touchscreen |
| <img src="docs/img/screen-phosphor.png" alt="Green phosphor style, with someone breaching the zone"><br>Phosphor style, zone breached | <img src="docs/img/screen-lost.png" alt="Grayscale style, with a signal lost banner"><br>Grayscale style, link lost |

*Drawn by the firmware in simulation. Zones and the heat map haven't been tested on the hardware yet.*

## Tests

Every change builds both ESP32 projects, then runs the two firmwares together: sensor bytes go in, and the tests check the packets, tracks and pixels that come out. They cover a loss at each of the 30 bytes in a frame, dropped packets, a dead link, people hidden or changing slots, and stale pixels. The stale-pixel test found a real bug in the lock animation.

```bash
node --test sim/test/*.test.js   # Node 22, nothing to install
node sim/accuracy.js             # the 200 random walks
sim/build.sh                     # rebuild docs/radar.wasm after changing firmware
```

## Build your own

<details>
<summary>Parts and wiring</summary>

| Unit | Parts |
|---|---|
| Sensor unit | ESP32-WROOM-32E board, HLK-LD2450, 1100 mAh LiPo, TP4056 charger, MT3608 boost converter, switch |
| Handheld | ELEGOO 2.8" ESP32 touchscreen (ESP32-32E board, ILI9341 display, XPT2046 touch) |

LD2450 TX to GPIO16, RX to GPIO17, VCC to 5 V, GND to GND. Mount it upright, facing the room. Lying flat, it measures up and down instead of left and right.

**Set the MT3608 to 5.0 V with a multimeter before connecting a board.** One of mine arrived set to 11.86 V. Check battery polarity too, because the TP4056 has no reverse protection.

</details>

<details>
<summary>Flash the firmware</summary>

Each unit is a [PlatformIO](https://platformio.org/) project. First set `DISPLAY_MAC` in `shared/RadarLink/radar_link.h` to your handheld's address, which it prints over serial when it starts.

```bash
cd radar-unit  && pio run -t upload
cd cyd-display && pio run -t upload
```

</details>

<details>
<summary>Folders</summary>

| Folder | Contents |
|---|---|
| `radar-unit/` | Sensor parser and radio sender |
| `cyd-display/` | Tracker, display and touch controls |
| `shared/` | The packet definition |
| `sim/` | Runs both firmwares off the hardware, with tests |
| `docs/` | The demo page |
| `cyd-probe/` | Test sketch that identified the display |
| `archive/` | One sketch per build phase |

</details>

## Next

- [ ] Rewire both units with thicker wire
- [ ] Write a UART receiver and frame decoder in Verilog
- [ ] Test the Verilog against recordings from this sensor
- [ ] Fit the speaker and enclosures

## Credits

This version was developed with AI assistance. Inspired by Stevee87's [Arduino-ESP32-Radarproject](https://github.com/Stevee87/Arduino-ESP32-Radarproject). Display graphics by [TFT_eSPI](https://github.com/Bodmer/TFT_eSPI).

[MIT](LICENSE) © 2026 Usmaan Aslam
