"""Render docs/img/architecture.png: block diagram + ESP-NOW packet layout."""
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

out = sys.argv[1] if len(sys.argv) > 1 else "architecture.png"
BG, BOX, EDGE, TXT, SUB, ACC, WARM = "#05080a", "#0c1619", "#25484e", "#e8f1f2", "#7fb0b6", "#3ee6c1", "#ff9f43"

fig = plt.figure(figsize=(16, 9), dpi=130)
fig.patch.set_facecolor(BG)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 160)
ax.set_ylim(0, 90)
ax.axis("off")


def box(x, y, w, h, title, lines, accent=EDGE, tsize=13):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4,rounding_size=1.6",
                                fc=BOX, ec=accent, lw=1.6))
    ax.text(x + 1.8, y + h - 2.6, title, color=TXT, fontsize=tsize, weight="bold", va="top")
    for i, s in enumerate(lines):
        ax.text(x + 1.8, y + h - 7.2 - i * 3.4, s, color=SUB, fontsize=10.5, va="top")


def arrow(x0, y0, x1, y1, label, sub=None, color=ACC):
    ax.add_patch(FancyArrowPatch((x0, y0), (x1, y1), arrowstyle="-|>", mutation_scale=18,
                                 color=color, lw=2))
    mx, my = (x0 + x1) / 2, (y0 + y1) / 2
    ax.text(mx, my + 2.2, label, color=TXT, fontsize=10.5, ha="center", weight="bold")
    if sub:
        ax.text(mx, my - 2.2, sub, color=SUB, fontsize=9.5, ha="center", va="top", linespacing=1.5)


ax.text(4, 85, "Two-unit handheld mmWave radar", color=TXT, fontsize=20, weight="bold")
ax.text(4, 80.5, "How a person's position gets from a 24 GHz sensor to a handheld display",
        color=SUB, fontsize=12)

# ---- top row: data path
box(3, 50, 30, 23, "HLK-LD2450", ["24 GHz FMCW mmWave radar", "up to 3 moving targets", "x, y, speed per target",
                                  "~6 m range, ±60° field of view"])
box(52, 50, 38, 23, "Radar node · ESP32-WROOM-32E",
    ["frame parser (30-byte frames)", "sign-magnitude decode, sanity bounds", "keeps the sensor's tracking slots",
     "one packet per frame, empty frames too"], accent=ACC)
box(109, 50, 48, 23, "Handheld · ESP32 + 2.8\" touchscreen",
    ["constant-velocity Kalman filter per target", "heading, true speed, closest-approach alerts",
     "touch lock (range, closure, bearing, aspect)", "4-bit sprite compositing at up to 30 fps"], accent=ACC)
arrow(33.6, 61.5, 51.4, 61.5, "UART 256 kbaud", "11.5 frames/s\n0 malformed")
arrow(90.6, 61.5, 108.4, 61.5, "ESP-NOW", "22 B, ~11 packets/s\n100% ACKed")

# ---- outputs under the handheld
outs = [("ILI9341 panel", "SPI @ 40 MHz"), ("XPT2046 touch", "separate SPI bus"),
        ("Speaker", "not fitted yet"), ("RGB status LED", "lock / alert / link")]
for i, (t, s) in enumerate(outs):
    x = 109 + i * 12.2
    ax.add_patch(FancyBboxPatch((x, 33), 10.8, 9.5, boxstyle="round,pad=0.3,rounding_size=1.2",
                                fc=BOX, ec=EDGE, lw=1.2))
    ax.text(x + 5.4, 39.6, t, color=TXT, fontsize=9, ha="center", weight="bold")
    ax.text(x + 5.4, 35.6, s, color=SUB, fontsize=7.8, ha="center")
    ax.add_patch(FancyArrowPatch((x + 5.4, 49.6), (x + 5.4, 43), arrowstyle="-|>", mutation_scale=11,
                                 color=EDGE, lw=1.3))

# ---- power chain under the radar node
ax.text(3, 43.5, "Power (radar node, on battery)", color=TXT, fontsize=12, weight="bold")
chain = ["LiPo cell", "TP4056 charger", "rocker switch", "MT3608 boost → 5.0 V", "board 5 V"]
x = 3
for i, c in enumerate(chain):
    w = 9.2 + len(c) * 0.62
    ax.add_patch(FancyBboxPatch((x, 33), w, 7, boxstyle="round,pad=0.3,rounding_size=1.2",
                                fc=BOX, ec=WARM if i in (1, 3) else EDGE, lw=1.2))
    ax.text(x + w / 2, 36.5, c, color=TXT, fontsize=9.5, ha="center", va="center")
    if i < len(chain) - 1:
        ax.add_patch(FancyArrowPatch((x + w + 0.3, 36.5), (x + w + 2.6, 36.5), arrowstyle="-|>",
                                     mutation_scale=10, color=WARM, lw=1.3))
    x += w + 3

# ---- packet layout
ax.text(3, 23.5, "RadarLink packet (shared header, both units)", color=TXT, fontsize=12, weight="bold")
fields = [("ver", 1), ("mask", 1), ("seq", 2)] + [(f"slot {i}: x · y · speed", 6) for i in range(3)]
unit, x0 = 5.4, 3
for name, n in fields:
    w = n * unit
    ax.add_patch(FancyBboxPatch((x0, 9), w - 0.6, 10, boxstyle="round,pad=0.1,rounding_size=0.8",
                                fc="#10262a" if "slot" in name else BOX, ec=ACC if "slot" in name else EDGE, lw=1.2))
    ax.text(x0 + (w - 0.6) / 2, 14.8, name, color=TXT, fontsize=10, ha="center", va="center", weight="bold")
    ax.text(x0 + (w - 0.6) / 2, 11.2, f"{n} B", color=SUB, fontsize=9, ha="center", va="center")
    x0 += w
ax.text(x0 + 2, 14.8, "= 22 bytes", color=ACC, fontsize=13, weight="bold", va="center")
ax.text(x0 + 2, 11.0, "packed struct, int16 mm and cm/s", color=SUB, fontsize=9.5, va="center")
ax.text(3, 4.5, "Version mismatch → packet rejected   ·   sequence gaps → counted as lost   ·   "
                "500 ms of silence → targets cleared, link-loss screen", color=SUB, fontsize=10)

fig.savefig(out, facecolor=BG)
print("wrote", out)
