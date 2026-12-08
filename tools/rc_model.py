#!/usr/bin/env python3
"""
1-RC equivalent circuit model of a Li-ion cell, used to check the BMS
SoC estimation.

    V = OCV(SoC) + I*R0 + V1          (I > 0 charging)
    dV1/dt = -V1/(R1*C1) + I/C1

Modes:
    sim     run a synthetic load profile through the model, feed the
            "measured" current (with sensor offset) to the same SoC
            algorithm as the firmware, and compare against the true SoC
    replay  take a CSV from bms_monitor.py, predict cell voltage from the
            BMS-reported SoC and compare with the measured voltage
    fit     estimate R0, R1, C1 from a discharge-pulse-and-rest CSV
            (columns: t_s, current_A, voltage_V)

    python rc_model.py sim --plot
    python rc_model.py replay run1.csv
    python rc_model.py fit pulse.csv
"""
import argparse
import csv
import math

import numpy as np

# Same table as firmware/src/bms_logic.c
OCV_SOC = np.arange(0, 101, 10, dtype=float)
OCV_V = np.array([3.270, 3.540, 3.620, 3.670, 3.710, 3.760,
                  3.850, 3.930, 4.010, 4.090, 4.180])

# Typical values for a 2500 mAh NMC 18650; replace with `fit` results
DEFAULT = dict(capacity_ah=2.5, r0=0.045, r1=0.025, c1=1500.0)


def ocv(soc):
    return np.interp(soc, OCV_SOC, OCV_V)


def soc_from_ocv(v):
    return float(np.interp(v, OCV_V, OCV_SOC))


class Cell1RC:
    def __init__(self, capacity_ah, r0, r1, c1, soc0=100.0):
        self.q = capacity_ah * 3600.0
        self.r0, self.r1, self.c1 = r0, r1, c1
        self.soc = soc0
        self.v1 = 0.0

    def step(self, i_a, dt):
        """Advance by dt seconds with current i_a (A, + charge). Returns terminal V."""
        a = math.exp(-dt / (self.r1 * self.c1))
        self.v1 = a * self.v1 + self.r1 * (1.0 - a) * i_a
        self.soc = min(100.0, max(0.0, self.soc + 100.0 * i_a * dt / self.q))
        return float(ocv(self.soc)) + i_a * self.r0 + self.v1


class SocEstimator:
    """Python copy of update_soc() in bms_logic.c."""

    REST_MA = 20
    REST_S = 30 * 60
    FULL_V = 4.180
    TAPER_MA = 125

    def __init__(self, capacity_ah, v_cell):
        self.cap_mah = capacity_ah * 1000.0
        self.soc = soc_from_ocv(v_cell)
        self.rest_s = 0.0
        self.ocv_done = True

    def step(self, i_ma, v_cell, dt):
        self.soc += (i_ma * dt / 3600.0) / self.cap_mah * 100.0
        if abs(i_ma) < self.REST_MA:
            self.rest_s += dt
            if self.rest_s >= self.REST_S and not self.ocv_done:
                self.soc = soc_from_ocv(v_cell)
                self.ocv_done = True
        else:
            self.rest_s = 0.0
            self.ocv_done = False
        if i_ma > 50 and v_cell >= self.FULL_V and i_ma < self.TAPER_MA:
            self.soc = 100.0
        self.soc = min(100.0, max(0.0, self.soc))
        return self.soc


def profile(dt):
    """(duration_s, current_A) segments: discharge, rest, pulsed load, rest, charge."""
    segs = [(20 * 60, -2.5), (40 * 60, 0.0)]
    segs += [(30, -5.0), (60, -1.0)] * 20
    segs += [(40 * 60, 0.0), (60 * 60, +1.25), (20 * 60, 0.0)]
    out = []
    for dur, i in segs:
        out += [i] * int(dur / dt)
    return np.array(out)


def run_sim(args):
    p = DEFAULT
    dt = 0.1
    cur = profile(dt)
    cell = Cell1RC(**p, soc0=90.0)
    v0 = float(ocv(90.0))
    est = SocEstimator(p["capacity_ah"], v0)

    rng = np.random.default_rng(1)
    t, true_soc, est_soc, volt = [], [], [], []
    for k, i_a in enumerate(cur):
        v = cell.step(i_a, dt)
        i_meas = i_a * 1000.0 + args.offset_ma + rng.normal(0, 10)
        v_meas = v + rng.normal(0, 0.002)
        if abs(i_a) < 1e-9:
            i_meas = args.offset_ma + rng.normal(0, 2)
        est.step(i_meas, v_meas, dt)
        t.append(k * dt)
        true_soc.append(cell.soc)
        est_soc.append(est.soc)
        volt.append(v)

    err = np.array(est_soc) - np.array(true_soc)
    print(f"sensor offset {args.offset_ma:+.0f} mA over {t[-1] / 3600:.1f} h")
    print(f"SoC error: max {np.max(np.abs(err)):.2f} %, final {err[-1]:+.2f} %, RMS {np.sqrt(np.mean(err ** 2)):.2f} %")

    if args.plot:
        import matplotlib.pyplot as plt
        th = np.array(t) / 3600
        fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
        ax[0].plot(th, cur)
        ax[0].set_ylabel("I (A)")
        ax[1].plot(th, true_soc, label="model (true)")
        ax[1].plot(th, est_soc, "--", label="BMS estimate")
        ax[1].set_ylabel("SoC %")
        ax[1].legend()
        ax[2].plot(th, err)
        ax[2].set_ylabel("error %")
        ax[2].set_xlabel("time (h)")
        plt.tight_layout()
        plt.show()


def run_replay(args):
    p = DEFAULT
    rows = list(csv.DictReader(open(args.csv)))
    if len(rows) < 2:
        raise SystemExit("not enough rows")

    cell = Cell1RC(**p)
    pred, meas = [], []
    for prev, row in zip(rows, rows[1:]):
        dt = (int(row["t_ms"]) - int(prev["t_ms"])) / 1000.0
        i_a = int(row["i_mA"]) / 1000.0
        cell.soc = float(row["soc_pct"])          # drive the model with the BMS SoC
        v_pred = cell.step(i_a, dt)
        v_meas = np.mean([int(row[k]) for k in ("v1_mV", "v2_mV", "v3_mV", "v4_mV")]) / 1000.0
        pred.append(v_pred)
        meas.append(v_meas)

    res = np.array(meas) - np.array(pred)
    print(f"{len(res)} samples")
    print(f"voltage residual: RMS {1000 * np.sqrt(np.mean(res ** 2)):.1f} mV, max {1000 * np.max(np.abs(res)):.1f} mV")
    print("A steady offset in the residual points to SoC drift or a wrong OCV table.")


def run_fit(args):
    rows = list(csv.DictReader(open(args.csv)))
    t = np.array([float(r["t_s"]) for r in rows])
    i = np.array([float(r["current_A"]) for r in rows])
    v = np.array([float(r["voltage_V"]) for r in rows])

    on = np.abs(i) > 0.05
    if not on.any():
        raise SystemExit("no pulse found")
    k_end = np.where(on)[0][-1]                    # last sample of the pulse
    i_pulse = abs(np.median(i[on]))

    v_end = v[k_end]
    v_jump = v[k_end + 1]                          # instant recovery -> R0
    v_rest = v[-1]                                 # fully relaxed -> R0 + R1

    r0 = (v_jump - v_end) / i_pulse
    r1 = (v_rest - v_jump) / i_pulse

    target = v_jump + 0.632 * (v_rest - v_jump)
    after = np.where(v[k_end + 1:] >= target)[0]
    tau = t[k_end + 1 + after[0]] - t[k_end + 1] if len(after) else float("nan")
    c1 = tau / r1 if r1 > 0 else float("nan")

    print(f"pulse current {i_pulse:.2f} A")
    print(f"R0 = {r0 * 1000:.1f} mohm")
    print(f"R1 = {r1 * 1000:.1f} mohm")
    print(f"tau = {tau:.1f} s  ->  C1 = {c1:.0f} F")


def main():
    ap = argparse.ArgumentParser(description="1-RC Li-ion cell model")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("sim")
    s.add_argument("--offset-ma", type=float, default=10.0, help="current sensor offset")
    s.add_argument("--plot", action="store_true")
    s.set_defaults(fn=run_sim)

    r = sub.add_parser("replay")
    r.add_argument("csv")
    r.set_defaults(fn=run_replay)

    f = sub.add_parser("fit")
    f.add_argument("csv")
    f.set_defaults(fn=run_fit)

    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
