#!/usr/bin/env python3
"""
Reads BMS telemetry from the serial port, prints it, and optionally logs
to CSV and plots live.

    python bms_monitor.py --port COM5 --log run1.csv --plot
"""
import argparse
import csv
import sys
import time
from collections import deque

STATES = {0: "IDLE", 1: "CHARGE", 2: "DISCHARGE", 3: "FAULT"}
FAULT_BITS = {0x01: "OV", 0x02: "UV", 0x04: "OT", 0x08: "UT_CHG", 0x10: "OC"}

CSV_FIELDS = ["t_ms", "v1_mV", "v2_mV", "v3_mV", "v4_mV", "i_mA",
              "temp_C", "soc_pct", "state", "faults", "bal_mask"]


def checksum(body):
    cs = 0
    for ch in body:
        cs ^= ord(ch)
    return cs


def parse_frame(line):
    """Return a dict for a valid $BMS frame, or None."""
    line = line.strip()
    if not line.startswith("$BMS,") or "*" not in line:
        return None
    body, _, cs_txt = line[1:].partition("*")
    try:
        if int(cs_txt, 16) != checksum(body):
            return None
        f = body.split(",")
        if len(f) != 12:
            return None
        return {
            "t_ms": int(f[1]),
            "v1_mV": int(f[2]), "v2_mV": int(f[3]),
            "v3_mV": int(f[4]), "v4_mV": int(f[5]),
            "i_mA": int(f[6]),
            "temp_C": int(f[7]) / 10.0,
            "soc_pct": int(f[8]) / 10.0,
            "state": int(f[9]),
            "faults": int(f[10], 16),
            "bal_mask": int(f[11], 16),
        }
    except ValueError:
        return None


def fault_names(bits):
    return "|".join(n for b, n in FAULT_BITS.items() if bits & b) or "-"


def fmt(d):
    cells = " ".join(f"{d[k] / 1000:.3f}" for k in ("v1_mV", "v2_mV", "v3_mV", "v4_mV"))
    pack = sum(d[k] for k in ("v1_mV", "v2_mV", "v3_mV", "v4_mV")) / 1000
    return (f"{d['t_ms'] / 1000:9.1f}s  cells {cells} V  pack {pack:6.3f} V  "
            f"I {d['i_mA'] / 1000:+6.2f} A  T {d['temp_C']:5.1f} C  "
            f"SoC {d['soc_pct']:5.1f} %  {STATES.get(d['state'], '?'):9s}  "
            f"faults {fault_names(d['faults'])}  bal {d['bal_mask']:04b}")


class LivePlot:
    def __init__(self, span=600):
        import matplotlib.pyplot as plt
        self.plt = plt
        self.t = deque(maxlen=span)
        self.v = [deque(maxlen=span) for _ in range(4)]
        self.i = deque(maxlen=span)
        self.soc = deque(maxlen=span)
        plt.ion()
        self.fig, (self.ax_v, self.ax_i, self.ax_s) = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
        self.lv = [self.ax_v.plot([], [], label=f"cell {n + 1}")[0] for n in range(4)]
        self.li, = self.ax_i.plot([], [])
        self.ls, = self.ax_s.plot([], [])
        self.ax_v.set_ylabel("V")
        self.ax_v.legend(loc="upper left", fontsize=8)
        self.ax_i.set_ylabel("A")
        self.ax_s.set_ylabel("SoC %")
        self.ax_s.set_xlabel("time (s)")

    def add(self, d):
        self.t.append(d["t_ms"] / 1000)
        for n, k in enumerate(("v1_mV", "v2_mV", "v3_mV", "v4_mV")):
            self.v[n].append(d[k] / 1000)
        self.i.append(d["i_mA"] / 1000)
        self.soc.append(d["soc_pct"])
        for n in range(4):
            self.lv[n].set_data(self.t, self.v[n])
        self.li.set_data(self.t, self.i)
        self.ls.set_data(self.t, self.soc)
        for ax in (self.ax_v, self.ax_i, self.ax_s):
            ax.relim()
            ax.autoscale_view()
        self.plt.pause(0.001)


def main():
    ap = argparse.ArgumentParser(description="4S BMS serial monitor")
    ap.add_argument("--port", required=True, help="e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--log", help="CSV file to write")
    ap.add_argument("--plot", action="store_true", help="live plot")
    args = ap.parse_args()

    import serial  # pyserial

    ser = serial.Serial(args.port, args.baud, timeout=1)
    writer = None
    logf = None
    if args.log:
        logf = open(args.log, "w", newline="")
        writer = csv.DictWriter(logf, fieldnames=CSV_FIELDS)
        writer.writeheader()
    plot = LivePlot() if args.plot else None

    bad = 0
    print(f"listening on {args.port} @ {args.baud}  (Ctrl+C to stop)")
    try:
        while True:
            raw = ser.readline().decode("ascii", errors="replace")
            if not raw:
                continue
            d = parse_frame(raw)
            if d is None:
                bad += 1
                continue
            print(fmt(d))
            if writer:
                writer.writerow(d)
                logf.flush()
            if plot:
                plot.add(d)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if logf:
            logf.close()
        print(f"\nbad frames: {bad}", file=sys.stderr)


if __name__ == "__main__":
    main()
