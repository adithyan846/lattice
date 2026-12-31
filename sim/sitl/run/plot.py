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
has_alt = bool(rows) and "alt_hold" in rows[0]

nrows = 5 if has_alt else 3
fig, axs = plt.subplots(nrows, 1, figsize=(10, 3 * nrows), sharex=True)
ax0, ax1, ax2 = axs[0], axs[1], axs[2]

ax0.plot(t, col("roll_sp"), "k--", label="roll setpoint")
ax0.plot(t, col("roll_true"), label="roll true (physics)")
ax0.plot(t, col("roll_est"), label="roll estimated (flight code)")
ax0.set_ylabel("roll [deg]"); ax0.legend(); ax0.grid(True)
ax1.plot(t, col("pitch_true"), label="pitch true")
ax1.plot(t, col("pitch_est"), label="pitch estimated")
ax1.set_ylabel("pitch [deg]"); ax1.legend(); ax1.grid(True)
for m in ("m1", "m2", "m3", "m4"):
    ax2.plot(t, col(m), label=m)
ax2.set_ylabel("motor [us]")
ax2.legend(ncol=4); ax2.grid(True)
ax2b = ax2.twinx(); ax2b.plot(t, col("alt_m"), "k:", label="altitude")
ax2b.set_ylabel("altitude [m] (dotted)")

if has_alt:
    hold = [float(r["alt_hold"]) > 0.5 for r in rows]
    ax3 = axs[3]
    ax3.plot(t, col("alt_est_cm"), label="estimated altitude")
    ax3.plot(t, col("alt_target_cm"), "k--", label="target altitude")
    ax3.plot(t, [x * 100.0 for x in col("alt_m")], ":", label="true altitude")
    if any(hold):
        ax3.fill_between(t, 0, 1, where=hold, transform=ax3.get_xaxis_transform(),
                         color="tab:green", alpha=0.12, label="hold active")
    ax3.set_ylabel("altitude [cm]"); ax3.legend(ncol=4); ax3.grid(True)

    ax4 = axs[4]
    ax4.plot(t, col("vs_cm_s"), label="vertical speed [cm/s]")
    ax4.set_ylabel("vertical speed [cm/s]"); ax4.set_xlabel("time [s]"); ax4.grid(True)
    ax4b = ax4.twinx()
    ax4b.plot(t, col("alt_thr"), color="tab:orange", label="hold throttle")
    ax4b.set_ylabel("hold throttle")
    ax4b.grid(False)
    lines = ax4.get_lines() + ax4b.get_lines()
    ax4.legend(lines, [l.get_label() for l in lines], loc="upper right")
else:
    ax2.set_xlabel("time [s]")

out = path.rsplit(".", 1)[0] + ".png"
fig.tight_layout(); fig.savefig(out, dpi=110)
print("saved", out)
