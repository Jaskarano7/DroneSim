import csv
import glob
import math
import os
import sys

import matplotlib.pyplot as plt

# Use the file given on the command line, or the newest flight_*.csv here.
if len(sys.argv) > 1:
    path = sys.argv[1]
else:
    files = glob.glob("flight_*.csv")
    if not files:
        sys.exit("No flight_*.csv found. Press L in DroneSim to record one.")
    path = max(files, key=os.path.getmtime)

with open(path, newline="") as f:
    rows = list(csv.DictReader(f))
if not rows:
    sys.exit(path + " has no data rows.")

d = {name: [float(r[name]) for r in rows] for name in rows[0]}
t = d["t"]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


print("File:", path)
print("RMS estimation error (estimate - truth):")
for name in ["x", "y", "z", "roll", "pitch", "yaw"]:
    errors = [e - tr for e, tr in zip(d["est_" + name], d["true_" + name])]
    if name in ("roll", "pitch", "yaw"):
        errors = [wrap(e) for e in errors]
    rms = math.sqrt(sum(e * e for e in errors) / len(errors))
    unit = "rad" if name in ("roll", "pitch", "yaw") else "m"
    print(f"  {name:5s} {rms:.4f} {unit}")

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