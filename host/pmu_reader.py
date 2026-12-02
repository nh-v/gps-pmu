# PMU reader - frequency, ROCOF and phasor once per second from the Teensy stream

import csv
from datetime import datetime, timezone

import matplotlib.pyplot as plt
import numpy as np
import serial

PORT = "COM3"
F0 = 60.0
WRAP = 2**32  # cycle counter wraps every ~7.16 s

ser = serial.Serial(PORT, 115200, timeout=0.1)

samples = []
pps = []
prev_freq = None
last_dropped = 0

log = open("pmu_log.csv", "w", newline="")
writer = csv.writer(log)
writer.writerow(["utc", "freq_hz", "rocof_hz_per_s", "magnitude_counts", "angle_deg", "samples"])

plt.ion()
fig, ax = plt.subplots()
(trace,) = ax.plot([], [])
ax.set_xlabel("seconds since start")
ax.set_ylabel("frequency (Hz)")
plot_t, plot_f = [], []


def parse_rmc(text):
    f = text.split(",")
    if len(f) < 10 or f[2] != "A":
        return None
    hh, mm, ss = int(f[1][0:2]), int(f[1][2:4]), int(f[1][4:6])
    dd, mo, yy = int(f[9][0:2]), int(f[9][2:4]), 2000 + int(f[9][4:6])
    return datetime(yy, mo, dd, hh, mm, ss, tzinfo=timezone.utc).timestamp()


def process_second(p0, p1):
    global prev_freq
    if p0["utc"] is None:
        return
    C = (p1["cyc"] - p0["cyc"]) % WRAP

    cyc = np.array([s[0] for s in samples], dtype=np.int64)
    adc = np.array([s[1] for s in samples], dtype=float)
    off = (cyc - p0["cyc"]) % WRAP
    inside = off < C
    tau = off[inside] / C
    x = adc[inside]
    n = len(x)
    if n < 1000:
        return

    order = np.argsort(tau)
    tau, x = tau[order], x[order]
    x = x - x.mean()

    # one-cycle DFT per nominal cycle, referenced to the UTC second
    cycle_idx = np.floor(tau * F0).astype(int)
    phasors, times = [], []
    for k in range(int(F0)):
        m = cycle_idx == k
        if m.sum() < 100:
            continue
        tw, xw = tau[m], x[m]
        phasors.append((2 / m.sum()) * np.sum(xw * np.exp(-2j * np.pi * F0 * tw)))
        times.append((k + 0.5) / F0)
    if len(phasors) < 30:
        return
    phasors = np.array(phasors)

    # angle drift rate gives the frequency offset
    ang = np.unwrap(np.angle(phasors))
    slope = np.polyfit(times, ang, 1)[0]
    freq = F0 + slope / (2 * np.pi)
    rocof = 0.0 if prev_freq is None else freq - prev_freq
    prev_freq = freq
    mag = float(np.mean(np.abs(phasors)))
    angle = float(np.degrees(np.angle(phasors[0])))

    stamp = datetime.fromtimestamp(p0["utc"], timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
    print(f"{stamp} UTC  f={freq:.4f} Hz  ROCOF={rocof:+.4f} Hz/s  |V|={mag:.0f}  "
          f"angle={angle:+.1f} deg  samples={n}  dropped={last_dropped}")
    writer.writerow([stamp, f"{freq:.5f}", f"{rocof:+.5f}", f"{mag:.1f}", f"{angle:.2f}", n])
    log.flush()

    plot_t.append(len(plot_t))
    plot_f.append(freq)
    trace.set_data(plot_t[-300:], plot_f[-300:])
    ax.relim()
    ax.autoscale_view()
    plt.pause(0.001)


def handle(line):
    global samples, pps, last_dropped
    if line.startswith("S,"):
        _, c, v = line.split(",")
        samples.append((int(c), int(v)))
    elif line.startswith("P,"):
        pps.append({"cyc": int(line[2:]), "utc": None})
        if len(pps) >= 3:
            # process one second behind so all its samples have arrived
            p0, p1 = pps[-3], pps[-2]
            process_second(p0, p1)
            C = (p1["cyc"] - p0["cyc"]) % WRAP
            samples = [s for s in samples if (s[0] - p1["cyc"]) % WRAP < 2 * C]
            pps = pps[-2:]
    elif line.startswith("D,"):
        last_dropped = int(line[2:])
    elif line.startswith("T,"):
        utc = parse_rmc(line[2:])
        if utc is not None and pps:
            pps[-1]["utc"] = utc


print("waiting for GPS fix...")
buf = b""
while True:
    buf += ser.read(ser.in_waiting or 1)
    lines = buf.split(b"\n")
    buf = lines.pop()
    for raw in lines:
        try:
            handle(raw.decode(errors="ignore").strip())
        except ValueError:
            pass
