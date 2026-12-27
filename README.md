# Handheld mmWave radar tracker

**A two-part radar that shows where people are in a room.** A small sensor unit tracks up to three moving people and sends their positions wirelessly to a handheld touchscreen, which draws them on a radar display.

![System diagram: the 24 GHz sensor feeds an ESP32 radar node, which sends 22-byte packets to a handheld ESP32 touchscreen](docs/img/architecture.png)

> **Status:** both units work and talk to each other. The speaker and enclosures aren't fitted yet, and I'm now reworking the project (see [What's next](#whats-next)).

## What it does

- **Tracks position, not just presence:** distance, direction and speed for each person
- **Smooths the signal:** a Kalman filter per person steadies the jumpy sensor readings
- **Remembers who's who:** each person keeps their number, even if they briefly disappear
- **Locks on:** tap someone to see their range, bearing and closing speed
- **Notices a lost link:** the display clears after half a second without data

## How it works

1. The **HLK-LD2450** sensor reports up to three targets in a 30-byte binary frame, 11 to 12 times a second.
2. The **radar node** (ESP32) finds the start of each frame, decodes it and throws out bad data.
3. It sends one 22-byte packet per frame over **ESP-NOW**, a direct ESP32-to-ESP32 link that needs no router.
4. The **handheld** (ESP32 with a 2.8" touchscreen) filters the positions and draws them.

Both units share [one packet definition](shared/RadarLink/radar_link.h), so they can't disagree about the format. Each packet carries a version number, and the handheld rejects any version it doesn't recognize.

## The interesting problem: people kept swapping dots

In the first version, the packet listed whoever was visible, packed to the front. When the first person left, everyone else moved up a place, and the display thought they had swapped.

The sensor already keeps each person in their own slot. The fix was to **keep those slots** and send a small bitmask saying which ones are in use. An empty slot now stays empty, and nobody changes identity.

## Results

Measured on the hardware:

| What | Result |
|---|---|
| Sensor frames | 11–12 per second, 0 malformed |
| Wireless packets | about 11 per second, all acknowledged |
| Full-screen redraw | about 31 ms, down from 61 ms after doubling the display's bus speed |

The filter was checked in **simulation**, using the same code as the firmware on a made-up walk with added noise. It cut the position error from **182 mm to 102 mm** (RMS, skipping the first five readings while the filter settles).

![Simulated walk: noisy raw readings in orange, the smoother filtered track in green](docs/img/kalman_walk.png)

## Lessons from the bench

- **Mount the sensor upright.** Lying flat, its left-right axis measures up and down, so every dot hugs the centre line.
- **Trust the board, not the listing.** The pin I was driving as a red LED was really the speaker amplifier's enable pin.
- **Redraw from a background copy.** Buttons drawn straight to the screen were being erased by the moving display.

## What's next

- [ ] Rework the core of the project by hand
- [ ] Build a UART receiver and the sensor's frame parser in Verilog
- [ ] Test the Verilog against recorded data from this sensor
- [ ] Test the zones and heat map on the hardware
- [ ] Fit the speaker, handheld battery and enclosures

<details>
<summary><strong>Hardware and wiring</strong></summary>

| Unit | Parts |
|---|---|
| Radar node | ESP32-WROOM-32E board, HLK-LD2450, 1100 mAh LiPo, TP4056 charger, MT3608 boost converter, rocker switch |
| Handheld | ELEGOO 2.8" ESP32 touchscreen (ILI9341 display, XPT2046 touch) |

**Radar node:** LD2450 TX → GPIO16, LD2450 RX → GPIO17, VCC → 5 V, GND → GND.

**Handheld:** display on MOSI 13, MISO 12, SCK 14, CS 15, DC 2, backlight 21. Touch on CLK 25, MOSI 32, MISO 39, CS 33, IRQ 36.

Set the MT3608 to 5.0 V with a multimeter **before** connecting a board.

</details>

<details>
<summary><strong>Build and flash</strong></summary>

Each unit is its own PlatformIO project. Set `DISPLAY_MAC` in `shared/RadarLink/radar_link.h` to your handheld's address first.

```bash
cd radar-unit   && pio run -t upload
cd cyd-display  && pio run -t upload
```

To rerun the filter check:

```bash
cd tools/kf_sim
g++ -O2 -std=c++17 kf_sim.cpp -o kf_sim && ./kf_sim > walk.csv
python plot_walk.py walk.csv kalman_walk.png
```

</details>

<details>
<summary><strong>What's in each folder</strong></summary>

| Folder | Contents |
|---|---|
| `radar-unit/` | Sensor parser and wireless sender |
| `cyd-display/` | Tracker, display and touch controls |
| `shared/` | The packet definition both units use |
| `cyd-probe/` | Test used to identify the display |
| `archive/` | Earlier versions, one per build phase |
| `tools/` | Filter simulation and diagram source |

</details>

## Who made it

Designed, built and tested by [Usmaan Aslam](https://github.com/flankyr), a first-year Computer Engineering student at the University of Toronto.

This version was developed with an AI-assisted workflow. It was inspired by Stevee87's [Arduino-ESP32-Radarproject](https://github.com/Stevee87/Arduino-ESP32-Radarproject).

[MIT](LICENSE) © 2026 Usmaan Aslam
