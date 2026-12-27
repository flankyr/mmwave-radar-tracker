"""Plot walk.csv (from kf_sim) on a radar-style fan: raw LD2450-like frames vs
the firmware's Kalman track.  Usage:  python plot_walk.py walk.csv out.png"""
import csv
import math
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

src = sys.argv[1] if len(sys.argv) > 1 else "walk.csv"
out = sys.argv[2] if len(sys.argv) > 2 else "kalman_walk.png"
rows = list(csv.DictReader(open(src)))
f = lambda k: [float(r[k]) / 1000 for r in rows]
tx, ty, rx, ry, kx, ky = f("true_x"), f("true_y"), f("raw_x"), f("raw_y"), f("kf_x"), f("kf_y")


def rmse(ax, ay):
    n = len(rows) - 5
    return 1000 * math.sqrt(sum((ax[i] - tx[i]) ** 2 + (ay[i] - ty[i]) ** 2 for i in range(5, len(rows))) / n)


BG, GRID, LABEL = "#05080a", "#1d3a3f", "#6fa7ad"
fig, ax = plt.subplots(figsize=(12, 6.75), dpi=150)
fig.patch.set_facecolor(BG)
ax.set_facecolor(BG)

# fan: +/-60 degrees, rings every metre to 6 m
for r in range(1, 7):
    th = [math.radians(a) for a in range(-60, 61)]
    ax.plot([r * math.sin(t) for t in th], [r * math.cos(t) for t in th], color=GRID, lw=1)
    ax.text(r * math.sin(math.radians(62)), r * math.cos(math.radians(62)), f"{r} m",
            color=LABEL, fontsize=9, ha="center", va="center")
for a in (-60, -30, 0, 30, 60):
    ax.plot([0, 6 * math.sin(math.radians(a))], [0, 6 * math.cos(math.radians(a))], color=GRID, lw=1)

ax.plot(tx, ty, color="#ffffff", lw=1.2, ls="--", alpha=0.55, label="true path")
ax.scatter(rx, ry, s=14, color="#ff9f43", alpha=0.75, label=f"raw frames  (error {rmse(rx, ry):.0f} mm RMS)")
ax.plot(kx, ky, color="#3ee6c1", lw=2.4, label=f"Kalman track  (error {rmse(kx, ky):.0f} mm RMS)")
ax.scatter([0], [0], s=90, color="#3ee6c1", zorder=5)
ax.text(0, -0.32, "radar", color=LABEL, fontsize=10, ha="center")

ax.set_xlim(-5.6, 5.6)
ax.set_ylim(-0.6, 6.2)
ax.set_aspect("equal")
ax.axis("off")
leg = ax.legend(loc="lower left", bbox_to_anchor=(0.0, 0.02), frameon=False, fontsize=11, labelcolor="#d8e6e8")
fig.text(0.5, 0.955, "Constant-velocity Kalman tracker: firmware filter code on a simulated walk",
         color="#e8f1f2", fontsize=15, ha="center", weight="bold")
fig.text(0.5, 0.915, "11.5 frames/s (the LD2450's measured rate) · 120 mm measurement noise per axis",
         color=LABEL, fontsize=11, ha="center")
plt.subplots_adjust(left=0.02, right=0.98, top=0.9, bottom=0.02)
fig.savefig(out, facecolor=BG)
print("wrote", out)
