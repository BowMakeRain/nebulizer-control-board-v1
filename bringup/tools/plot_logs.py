#!/usr/bin/env python3
"""Plot every bridge.py CSV in logs/: heater power, thermistor temperature, pressure, flow vs time.

usage: tools/plot_logs.py [--logs logs] [--out analysis/plots] [--min-rows 100]
One PNG per CSV plus all_runs.pdf (one page per CSV). Data are 1 s means of the ~10 Hz telemetry rows.
"""
import argparse, glob, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import pandas as pd

# Rainmaker brand palette (light theme: Mist background, Obsidian text, Cloud grid)
FOREST, PINE, GRASS, SAGE = "#1C2C26", "#103D1D", "#275F4B", "#628C7D"
BRONZE, ICE, MIST, CLOUD, OBS = "#DABA89", "#BAF7FF", "#F5F5F1", "#E0DED7", "#030200"

# heater -> INA740 power monitor ref (bus/addr table in NebulizerLab.ino DEVS)
HEATERS = [("reg", "REG", "U9", FOREST, "-"), ("nozzle", "NOZZLE", "U12", BRONZE, "-"),
           ("extra1", "AIR TANK (Extra 1)", "U15", SAGE, "-"), ("extra2", "Tank 2nd thermistor (Extra 2)", "U10", GRASS, "--"),
           ("extra3", "EXTRA 3", "U13", PINE, ":"), ("extra4", "EXTRA 4", "U16", ICE, "-")]
PRESS = [("U17.Pressure (psi)", "pre solenoid (P1)", BRONZE), ("U14.Pressure (psi)", "post solenoid (P0)", FOREST)]
FLOW_COLS = ["J6.Flow (ml/min)"]


def load(path):
    d = pd.read_csv(path, low_memory=False)
    d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("host_iso").set_index("t").sort_index()
    num = d.drop(columns=[c for c in d.columns if d[c].dtype == object], errors="ignore")
    num = num.apply(pd.to_numeric, errors="coerce")
    for k, *_ in HEATERS:                                  # drop invalid thermistor samples (open/short or out of range)
        c, ok = f"{k}.T_c", f"{k}.T_ok"
        bad = ~num[c].between(-20, 150)
        if ok in num: bad |= num[ok] == 0
        num[c] = num[c].mask(bad)
    d1 = num.resample("1s").mean()
    for k, name, ref, *_ in HEATERS:                       # INA reads instantaneous PWM current; average over 10 s
        c = f"{ref}.Power (W)"
        if c in d1: d1[c] = d1[c].rolling(10, min_periods=1, center=True).mean()
    return d, d1


def style(ax):
    ax.set_facecolor(MIST)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    for s in ("left", "bottom"): ax.spines[s].set_color(SAGE)
    ax.grid(True, color=CLOUD, lw=0.8); ax.tick_params(colors=OBS, labelsize=9)


def plot_run(path, outdir):
    raw, d = load(path)
    t0, t1 = d.index[0], d.index[-1]
    fig, axs = plt.subplots(4, 1, figsize=(12, 10.5), sharex=True, facecolor=MIST,
                            gridspec_kw={"height_ratios": [1.2, 1.2, 1, 0.8], "hspace": 0.12})
    for ax in axs: style(ax)

    ax = axs[0]                                           # heater power
    for k, name, ref, col, ls in HEATERS:
        c = f"{ref}.Power (W)"
        if c in d and d[c].quantile(0.95) > 1.0: ax.plot(d.index, d[c], color=col, ls=ls, lw=1.3, label=name)
    ax.set_ylabel("Heater power (W), 10 s mean", color=OBS)

    ax = axs[1]                                           # thermistor temperature
    for k, name, ref, col, ls in HEATERS:
        c = f"{k}.T_c"
        used = k in ("reg", "nozzle", "extra1", "extra2") or d.get(f"{ref}.Power (W)", pd.Series([0.0])).quantile(0.95) > 1.0
        if c in d and d[c].notna().sum() > 10 and used:       # unused extra channels (no heater load) are left off
            ax.plot(d.index, d[c], color=col, ls=ls, lw=1.3, label=name)
    ax.set_ylabel("Thermistor temperature (°C)", color=OBS)

    ax = axs[2]                                           # pressure
    for c, name, col in PRESS:
        if c in d and d[c].notna().any(): ax.plot(d.index, d[c], color=col, lw=1.3, label=name)
    ax.set_ylabel("Pressure (psi)", color=OBS)

    ax = axs[3]                                           # flow
    fc = [c for c in FLOW_COLS if c in d and d[c].notna().any()]
    for c in fc: ax.plot(d.index, d[c], color=FOREST, lw=1.3, label="Flow sensor (J6)")
    if not fc:
        ax.text(0.5, 0.5, "No flow data in this run (flow sensor J6 not responding)", transform=ax.transAxes,
                ha="center", va="center", color=OBS, fontsize=10)
        ax.set_yticks([])
    ax.set_ylabel("Flow (ml/min)", color=OBS)

    # e-fuse power cut marker
    pg = raw["gpio.FUSE_PG"].astype(float)
    cut = pg[(pg == 0)].index
    if len(cut) and raw["gpio.FUSE_PG"].iloc[0] == 1:
        tc = cut[0]
        for ax in axs: ax.axvline(tc, color=OBS, lw=1.1, ls=(0, (4, 3)))
        axs[0].annotate("e-fuse power-good lost", (tc, 1), xycoords=("data", "axes fraction"), xytext=(4, -12),
                        textcoords="offset points", fontsize=9, color=OBS)

    for ax in axs[:2]:                                     # headroom so the legend never sits on the data
        lo, hi = ax.get_ylim(); ax.set_ylim(lo, hi + 0.22 * (hi - lo))
    for ax in axs:
        h, l = ax.get_legend_handles_labels()
        if h: ax.legend(loc="upper left", ncol=6, fontsize=8.5, frameon=False, labelcolor=OBS, bbox_to_anchor=(0, 1.02))
    axs[-1].xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
    axs[-1].set_xlabel("Host local time on " + t0.strftime("%Y-%m-%d") + " (HH:MM)", color=OBS)

    day = t0.strftime("%Y-%m-%d"); a, b = t0.strftime("%H:%M"), t1.strftime("%H:%M")
    fig.text(0.07, 0.965, f"Heater power, temperature, pressure and flow, {day} {a}–{b}",
             fontsize=14, fontweight="bold", color=OBS, ha="left")
    fig.text(0.07, 0.94, f"Nebulizer control board v1 bench run · {len(raw):,} telemetry rows, 1 s means (power: 10 s mean) · "
             "host local time, not UTC", fontsize=9.5, color=GRASS, ha="left")
    fig.text(0.07, 0.012, f"Source: {os.path.basename(path)} (bridge.py CSV, observed, unprocessed apart from 1 s averaging). "
             "Dashed vertical line = first row with FUSE_PG low.", fontsize=8.5, color=OBS, ha="left")
    fig.subplots_adjust(left=0.07, right=0.98, top=0.90, bottom=0.07)
    png = os.path.join(outdir, os.path.basename(path).replace(".csv", ".png"))
    fig.savefig(png, dpi=170, facecolor=MIST)
    return fig, png


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default="logs"); ap.add_argument("--out", default="analysis/plots")
    ap.add_argument("--min-rows", type=int, default=100)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    files = [f for f in sorted(glob.glob(os.path.join(a.logs, "nebulizer_*.csv")))
             if sum(1 for _ in open(f)) - 1 >= a.min_rows]
    with PdfPages(os.path.join(a.out, "all_runs.pdf")) as pdf:
        for f in files:
            fig, png = plot_run(f, a.out); pdf.savefig(fig, facecolor=MIST); plt.close(fig); print(png)
