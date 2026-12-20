#!/usr/bin/env python3
"""Plot a SITL run:  python3 sim/sitl/run/plot.py sitl.csv  -> sitl.png"""
import csv, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

path = sys.argv[1] if len(sys.argv) > 1 else "sitl.csv"
rows = list(csv.DictReader(open(path)))
t = [float(r["t_s"]) for r in rows]
col = lambda k: [float(r[k]) for r in rows]

fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
ax[0].plot(t, col("roll_sp"), "k--", label="roll setpoint")
ax[0].plot(t, col("roll_true"), label="roll true (physics)")
ax[0].plot(t, col("roll_est"), label="roll estimated (flight code)")
ax[0].set_ylabel("roll [deg]"); ax[0].legend(); ax[0].grid(True)
ax[1].plot(t, col("pitch_true"), label="pitch true")
ax[1].plot(t, col("pitch_est"), label="pitch estimated")
ax[1].set_ylabel("pitch [deg]"); ax[1].legend(); ax[1].grid(True)
for m in ("m1", "m2", "m3", "m4"):
    ax[2].plot(t, col(m), label=m)
ax[2].set_ylabel("motor [us]"); ax[2].set_xlabel("time [s]")
ax[2].legend(ncol=4); ax[2].grid(True)
ax2 = ax[2].twinx(); ax2.plot(t, col("alt_m"), "k:", label="altitude")
ax2.set_ylabel("altitude [m] (dotted)")
out = path.rsplit(".", 1)[0] + ".png"
fig.tight_layout(); fig.savefig(out, dpi=110)
print("saved", out)
