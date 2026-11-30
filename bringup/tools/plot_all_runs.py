#!/usr/bin/env python3
"""All bridge.py CSVs back to back on one continuous time axis: heater power, thermistor temperature, pressure, flow.

usage: tools/plot_all_runs.py [--logs logs] [--out analysis/plots/all_runs_timeline.png] [--min-rows 100]
Gaps between recordings are left as gaps. Dashed lines mark the first FUSE_PG-low row in a run (e-fuse power cut).
"""
import argparse, glob, os, warnings
import matplotlib
matplotlib.use("Agg")
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
import pandas as pd

warnings.filterwarnings("ignore")
FOREST, PINE, GRASS, SAGE = "#1C2C26", "#103D1D", "#275F4B", "#628C7D"
BRONZE, ICE, MIST, CLOUD, OBS = "#DABA89", "#BAF7FF", "#F5F5F1", "#E0DED7", "#030200"
HEATERS = [("reg", "REG", "U9", FOREST, "-"), ("nozzle", "NOZZLE", "U12", BRONZE, "-"),
           ("extra1", "AIR TANK (Extra 1)", "U15", SAGE, "-"), ("extra2", "Tank 2nd thermistor (Extra 2)", "U10", GRASS, "--")]


def load(path):
    d = pd.read_csv(path, low_memory=False)
    d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("host_iso").set_index("t").sort_index()
    pg = d["gpio.FUSE_PG"].astype(float)
    cut = pg.index[pg == 0][0] if (pg == 0).any() and pg.iloc[0] == 1 else None
    n = d.drop(columns=[c for c in d.columns if d[c].dtype == object]).apply(pd.to_numeric, errors="coerce")
    for k, *_ in HEATERS:                                   # invalid thermistor samples -> gap
        n[f"{k}.T_c"] = n[f"{k}.T_c"].mask(~n[f"{k}.T_c"].between(-20, 150) | (n[f"{k}.T_ok"] == 0))
    r = n.resample("1s").mean()
    for _, _, ref, *_ in HEATERS[:3]: r[f"{ref}.Power (W)"] = r[f"{ref}.Power (W)"].rolling(10, min_periods=1, center=True).mean()
    return r, len(d), cut


def style(ax):
    ax.set_facecolor(MIST)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    for s in ("left", "bottom"): ax.spines[s].set_color(SAGE)
    ax.grid(True, color=CLOUD, lw=0.8); ax.tick_params(colors=OBS, labelsize=9)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default="logs"); ap.add_argument("--out", default="analysis/plots/all_runs_timeline.png")
    ap.add_argument("--min-rows", type=int, default=100)
    a = ap.parse_args()
    files = [f for f in sorted(glob.glob(os.path.join(a.logs, "nebulizer_*.csv"))) if sum(1 for _ in open(f)) - 1 >= a.min_rows]
    runs = [(os.path.basename(f), *load(f)) for f in files]
    t0, t1 = runs[0][1].index[0], runs[-1][1].index[-1]

    fig, axs = plt.subplots(4, 1, figsize=(15, 11), sharex=True, facecolor=MIST,
                            gridspec_kw={"height_ratios": [1.2, 1.2, 1, 0.8], "hspace": 0.12})
    for ax in axs: style(ax)
    seen = set()
    for i, (name, d, n, cut) in enumerate(runs):
        lab = lambda k: None if k in seen else (seen.add(k) or k)
        for k, nm, ref, c, ls in HEATERS[:3]:
            if d[f"{ref}.Power (W)"].quantile(0.95) > 1.0: axs[0].plot(d.index, d[f"{ref}.Power (W)"], color=c, ls=ls, lw=1.2, label=lab(nm))
        for k, nm, ref, c, ls in HEATERS: axs[1].plot(d.index, d[f"{k}.T_c"], color=c, ls=ls, lw=1.2, label=lab(nm + " "))
        axs[2].plot(d.index, d["U17.Pressure (psi)"], color=BRONZE, lw=1.2, label=lab("pre solenoid (P1)"))
        axs[2].plot(d.index, d["U14.Pressure (psi)"], color=FOREST, lw=1.2, label=lab("post solenoid (P0)"))
        if "J6.Flow (ml/min)" in d and d["J6.Flow (ml/min)"].notna().any():
            axs[3].plot(d.index, d["J6.Flow (ml/min)"], color=FOREST, lw=1.0, label=lab("Flow sensor (J6)"))
        else:
            axs[3].axvspan(d.index[0], d.index[-1], color=CLOUD, alpha=0.7, lw=0, label=lab("no flow data (sensor not responding)"))
        for ax in axs:                                       # run boundaries
            ax.axvline(d.index[0], color=SAGE, lw=0.8)
        axs[0].text(d.index[0], 1.02, f" Run {i + 1}  {d.index[0]:%H:%M}", transform=axs[0].get_xaxis_transform(), fontsize=9, color=OBS, ha="left", va="bottom")
        if cut is not None:
            for ax in axs: ax.axvline(cut, color=OBS, lw=1.2, ls=(0, (4, 3)))
            axs[0].text(cut, 0.97, "e-fuse power-good lost ", transform=axs[0].get_xaxis_transform(), rotation=90,
                        va="top", ha="right", fontsize=8.5, color=OBS)
    for ax in axs[:2]:
        lo, hi = ax.get_ylim(); ax.set_ylim(lo, hi + 0.18 * (hi - lo))
    axs[0].set_ylabel("Heater power (W), 10 s mean", color=OBS); axs[1].set_ylabel("Thermistor temperature (°C)", color=OBS)
    axs[2].set_ylabel("Pressure (psi)", color=OBS); axs[3].set_ylabel("Flow (ml/min)", color=OBS)
    for ax in axs:
        if ax.get_legend_handles_labels()[0]: ax.legend(loc="upper left", ncol=6, fontsize=8.5, frameon=False, labelcolor=OBS, bbox_to_anchor=(0, 1.04))
    axs[-1].xaxis.set_major_locator(mdates.MinuteLocator(byminute=range(0, 60, 10)))
    axs[-1].xaxis.set_major_formatter(mdates.DateFormatter("%H:%M"))
    axs[-1].set_xlim(t0 - pd.Timedelta(minutes=1), t1 + pd.Timedelta(minutes=1))
    axs[-1].set_xlabel("Host local time on " + t0.strftime("%Y-%m-%d") + " (HH:MM)", color=OBS)
    fig.text(0.055, 0.972, f"Heater power, temperature, pressure and flow across all runs, {t0:%Y-%m-%d} {t0:%H:%M}–{t1:%H:%M}",
             fontsize=14, fontweight="bold", color=OBS)
    fig.text(0.055, 0.952, f"Nebulizer control board v1 bench runs · {len(runs)} recordings, {sum(r[2] for r in runs):,} telemetry rows, 1 s means "
             "(power: 10 s mean) · host local time, not UTC · gaps between recordings are not interpolated", fontsize=9.5, color=GRASS)
    fig.text(0.055, 0.012, "Source: logs/" + ", ".join(r[0].replace("nebulizer_", "").replace(".csv", "") for r in runs) +
             " (bridge.py CSVs, observed). Dashed vertical line = first row with FUSE_PG low.", fontsize=8, color=OBS)
    fig.subplots_adjust(left=0.055, right=0.985, top=0.925, bottom=0.07)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    fig.savefig(a.out, dpi=170, facecolor=MIST); print(a.out)
