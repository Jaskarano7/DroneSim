import csv
import glob
import os
import sys

LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "FlightLogs")

if len(sys.argv) > 1:
    path = sys.argv[1]
else:
    files = glob.glob(os.path.join(LOG_DIR, "flight_*.csv"))
    if not files:
        sys.exit("No flight logs in FlightLogs.")
    path = max(files, key=os.path.getmtime)

with open(path, newline="") as f:
    rows = list(csv.DictReader(f))

t = [float(r["t"]) for r in rows]
x = [float(r["true_x"]) for r in rows]
goal = [float(r["tgt_x"]) for r in rows]

start = next((i for i in range(1, len(rows)) if goal[i] - goal[i - 1] > 0.5), None)
if start is None:
    sys.exit("No step found. Press L first, then J.")

# Use the data until the target changes again.
end = start
while end < len(rows) and abs(goal[end] - goal[start]) < 1e-6:
    end += 1

size = goal[start] - x[start]
time = [t[i] - t[start] for i in range(start, end)]
progress = [(x[i] - x[start]) / size for i in range(start, end)]

t10 = next((tm for tm, p in zip(time, progress) if p >= 0.1), None)
t90 = next((tm for tm, p in zip(time, progress) if p >= 0.9), None)
outside = [tm for tm, p in zip(time, progress) if abs(p - 1.0) * size > 0.05]
settled = abs(progress[-1] - 1.0) * size <= 0.05

print("File:", path)
print(f"step size : {size:.2f} m")
print("rise time :", "not reached" if t90 is None else f"{t90 - t10:.2f} s")
print(f"overshoot : {max(0.0, max(progress) - 1.0) * 100:.1f} %")
if settled:
    print(f"settling  : {max(outside, default=0.0):.2f} s")
else:
    print("settling  : not settled, record longer")