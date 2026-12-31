import csv
import glob
import math
import os
import sys

import matplotlib.pyplot as plt

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "FlightLogs")

# Use the file given on the command line, or the newest one in FlightLogs.
if len(sys.argv) > 1:
    path = sys.argv[1]
else:
    files = glob.glob(os.path.join(LOG_DIR, "flight_*.csv"))
    if not files:
        sys.exit("No flight logs in FlightLogs. Press L in DroneSim to record one.")
    path = max(files, key=os.path.getmtime)

with open(path, newline="") as f:
    rows = list(csv.DictReader(f))
if not rows:
    sys.exit(path + " has no data rows.")

d = {name: [float(r[name]) for r in rows] for name in rows[0]}
t = d["t"]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values))


print("File:", path)
print("RMS estimation error (estimate - truth):")
for name in ["x", "y", "z", "roll", "pitch", "yaw"]:
    errors = [e - tr for e, tr in zip(d["est_" + name], d["true_" + name])]
    angle = name in ("roll", "pitch", "yaw")
    if angle:
        errors = [wrap(e) for e in errors]
    print(f"  {name:5s} {rms(errors):.4f} {'rad' if angle else 'm'}")

print("RMS tracking error (truth - target), meaningful for a hover recording:")
for name in ["x", "y", "z"]:
    errors = [tr - tg for tr, tg in zip(d["true_" + name], d["tgt_" + name])]
    print(f"  {name:5s} {rms(errors):.4f} m")

fig, axes = plt.subplots(3, 2, figsize=(14, 9), sharex=True)
for row, (pos, angle) in enumerate(zip(["x", "y", "z"], ["roll", "pitch", "yaw"])):
    ax = axes[row][0]
    ax.plot(t, d["true_" + pos], label="truth")
    ax.plot(t, d["est_" + pos], label="estimate", alpha=0.7)
    ax.plot(t, d["tgt_" + pos], "k--", label="target")
    ax.set_ylabel(pos + " [m]")
    ax.grid(True)

    ax = axes[row][1]
    ax.plot(t, d["true_" + angle], label="truth")
    ax.plot(t, d["est_" + angle], label="estimate", alpha=0.7)
    ax.set_ylabel(angle + " [rad]")
    ax.grid(True)
axes[0][0].legend()
axes[2][0].set_xlabel("time [s]")
axes[2][1].set_xlabel("time [s]")
fig.tight_layout()

plt.figure(figsize=(7, 7))
plt.plot(d["true_x"], d["true_y"], label="truth")
plt.plot(d["est_x"], d["est_y"], label="estimate", alpha=0.7)
plt.xlabel("x forward [m]")
plt.ylabel("y left [m]")
plt.title("Top view")
plt.axis("equal")
plt.grid(True)
plt.legend()

plt.show()