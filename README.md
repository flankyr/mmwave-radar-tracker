# Handheld mmWave radar

A two-unit ESP32 radar that tracks up to three people and shows where each one is heading. A 24 GHz sensor reports noisy points. A Kalman filter on the handheld turns them into people with a position, speed, heading and number. A personal project by [Usmaan Aslam](https://github.com/flankyr), a Computer Engineering student at the University of Toronto.

<a href="https://flankyr.github.io/mmwave-radar-tracker/"><picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/demo-dark.webp"><img src="docs/img/demo-light.webp" alt="The live demo: scattered sensor readings become smooth tracks with heading arrows. One person is locked, hidden for a second and picked up again with the same number, then another triggers a proximity alert"></picture></a>

**[Open the live demo](https://flankyr.github.io/mmwave-radar-tracker/).** It runs the real firmware of both units in your browser. Drag people around, hide one, or lock on from the touchscreen. The people and the sensor readings are simulated.

**Status:** working model with one radar. Next is three radars tracking at once for 360° coverage, processed by custom UART receivers on an FPGA.

## Tracking

Each person gets a constant-velocity Kalman filter that runs on the handheld. It adds what the sensor can't report:

- **Speed and heading.** The sensor only measures speed towards or away from itself. The filter estimates full velocity from how positions change.
- **Identity.** Someone who disappears is carried forward for up to 2.5 seconds. If they reappear close to the prediction, they keep their number.
- **Warnings.** Velocity gives the closest point of approach, so the handheld can alert before someone is near.
- **Smooth motion.** The sensor reports 11 to 12 times a second. The handheld predicts between readings and draws at 30 frames a second.

| 200 simulated walks | From the readings | After the filter |
|---|---|---|
| Position error, RMS | 170 mm | **117 mm** |
| Velocity error, RMS | 2.76 m/s | **0.53 m/s** |
| Same number after a second hidden | – | **159 of 200** |

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/walk-dark.svg"><img src="docs/img/walk-light.svg" alt="One simulated walk: scattered sensor readings, the filtered track, and the actual path"></picture>

*One of the walks. The simulation assumes 120 mm of random error on each axis, which hasn't been checked against the real sensor. Velocity from the readings is the difference between two in a row.*

## How it works

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/architecture-dark.svg"><img src="docs/img/architecture-light.svg" alt="HLK-LD2450 radar to ESP32 radar node over UART in 30-byte frames, then to the ESP32 touchscreen over ESP-NOW in 22-byte packets"></picture>

The radar node finds and checks each [sensor frame](radar-unit/include/ld2450.h), then sends it as one [22-byte packet](shared/RadarLink/radar_link.h) straight to the handheld, with no router. On the hardware it decoded 11 to 12 frames a second with none malformed, and every packet was acknowledged.

## Next: three radars, 360°

<picture><source media="(prefers-color-scheme: dark)" srcset="docs/img/next-dark.svg"><img src="docs/img/next-light.svg" alt="Planned design: three LD2450 sensors, each covering 120 degrees, feed three UART receivers and frame decoders on an FPGA, then an ESP32 and the handheld"></picture>

- [ ] UART receiver and frame decoder in Verilog
- [ ] Test them against recordings from the sensor
- [ ] Three sensors decoded in parallel on an FPGA
- [ ] One 360° picture on the handheld

## Tests

Every change builds both ESP32 projects, then runs the two firmwares together, from sensor bytes to screen pixels.

```bash
node --test sim/test/*.test.js   # Node 22, nothing to install
node sim/accuracy.js             # the tracking results above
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

**Set the MT3608 to 5.0 V with a multimeter before connecting a board.** They often arrive set much higher. Check battery polarity too, because the TP4056 has no reverse protection.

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

## Credits

The idea came from Stevee87's [Arduino-ESP32-Radarproject](https://github.com/Stevee87/Arduino-ESP32-Radarproject), which plots the sensor's points directly. The Kalman tracking, identities, lock and approach warnings are new here. This version was developed with AI assistance. Display graphics by [TFT_eSPI](https://github.com/Bodmer/TFT_eSPI).

[MIT](LICENSE) © 2026 Usmaan Aslam
