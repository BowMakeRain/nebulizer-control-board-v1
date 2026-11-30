#!/usr/bin/env python3
"""Detail plots for chosen bridge.py CSVs: heater power/duty/temperature+setpoint, pressure, supply rail, e-fuse current/temp.

usage: tools/plot_zoom.py            (makes the figures for the 2026-11-23 21:01 and 21:27 runs)
Also has a full-rate close-up of the e-fuse cut (no averaging) so the order of events is visible.
"""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.dates as mdates
import matplotlib.pyplot as plt
import pandas as pd

FOREST, PINE, GRASS, SAGE = "#1C2C26", "#103D1D", "#275F4B", "#628C7D"
BRONZE, ICE, MIST, CLOUD, OBS = "#DABA89", "#BAF7FF", "#F5F5F1", "#E0DED7", "#030200"
H3 = [("reg", "REG", "U9", FOREST, "-"), ("nozzle", "NOZZLE", "U12", BRONZE, "-"), ("extra1", "AIR TANK (Extra 1)", "U15", SAGE, "-")]
T4 = H3 + [("extra2", "Tank 2nd thermistor (Extra 2)", "U10", GRASS, "--")]
INAS = ["U9", "U12", "U15", "U10", "U13", "U16"]
OUT = "analysis/plots/detail"


def load(path):
    d = pd.read_csv(path, low_memory=False)
    d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("host_iso").set_index("t").sort_index()
    d = d.drop(columns=[c for c in d.columns if d[c].dtype == object]).apply(pd.to_numeric, errors="coerce")
    for k, *_ in T4:                                         # invalid thermistor samples -> gap
        bad = ~d[f"{k}.T_c"].between(-20, 150) | (d[f"{k}.T_ok"] == 0)
        d[f"{k}.T_c"] = d[f"{k}.T_c"].mask(bad)
    d = d.copy()
    d["rail_min"] = d[[f"{r}.Bus voltage (V)" for r in INAS]].min(axis=1)
    d["rail_max"] = d[[f"{r}.Bus voltage (V)" for r in INAS]].max(axis=1)
    d["rail_med"] = d[[f"{r}.Bus voltage (V)" for r in INAS]].median(axis=1)
    return d


def style(ax):
    ax.set_facecolor(MIST)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    for s in ("left", "bottom"): ax.spines[s].set_color(SAGE)
    ax.grid(True, color=CLOUD, lw=0.8); ax.tick_params(colors=OBS, labelsize=9)


def finish(fig, axs, title, sub, src, t0, fmt):
    for ax in axs:
        h, _ = ax.get_legend_handles_labels()
        if h: ax.legend(loc="upper left", ncol=6, fontsize=8.5, frameon=False, labelcolor=OBS, bbox_to_anchor=(0, 1.04))
    axs[-1].xaxis.set_major_formatter(mdates.DateFormatter(fmt))
    axs[-1].set_xlabel("Host local time on " + t0.strftime("%Y-%m-%d") + " (" + fmt.replace("%", "") + ")", color=OBS)
    fig.text(0.07, 0.972, title, fontsize=14, fontweight="bold", color=OBS, ha="left")
    fig.text(0.07, 0.953, sub, fontsize=9.5, color=GRASS, ha="left")
    fig.text(0.07, 0.01, src, fontsize=8.5, color=OBS, ha="left")
    fig.subplots_adjust(left=0.08, right=0.98, top=0.93, bottom=0.06)


def headroom(ax, f=0.2):
    lo, hi = ax.get_ylim(); ax.set_ylim(lo, hi + f * (hi - lo))


def detail(path, t0=None, t1=None, tag=""):
    raw = load(path)
    d = raw.resample("1s").mean()
    for _, _, ref, *_ in H3: d[f"{ref}.Power (W)"] = d[f"{ref}.Power (W)"].rolling(10, min_periods=1, center=True).mean()
    d["fuseT_c"] = (25 + (d["U11.CH7 FUSE_TEMP"] * 1000 - 678) / 2.73).where(d["rail_med"] > 10)   # TEMP pin only valid with VIN present
    if t0: d = d.loc[t0:t1]; raw = raw.loc[t0:t1]
    ts, te = d.index[0], d.index[-1]
    fig, axs = plt.subplots(7, 1, figsize=(12, 15), sharex=True, facecolor=MIST,
                            gridspec_kw={"height_ratios": [1.1, 0.9, 1.2, 1, 0.8, 0.8, 0.8], "hspace": 0.13})
    for ax in axs: style(ax)
    for k, n, ref, c, ls in H3:
        axs[0].plot(d.index, d[f"{ref}.Power (W)"], color=c, ls=ls, lw=1.3, label=n)
        axs[1].plot(d.index, d[f"{k}.duty_pct"], color=c, ls=ls, lw=1.3, label=n)
    axs[0].set_ylabel("Heater power (W)\n10 s mean", color=OBS); axs[1].set_ylabel("Heater duty (%)", color=OBS)
    for k, n, ref, c, ls in T4:
        axs[2].plot(d.index, d[f"{k}.T_c"], color=c, ls=ls, lw=1.4, label=n)
    for k, n, ref, c, ls in H3:                              # setpoints, only while that heater is in PID
        sp = d[f"{k}.sp_c"].where(d[f"{k}.mode"].round() == 2)
        axs[2].plot(d.index, sp, color=c, lw=0.9, ls=(0, (1, 2)), alpha=0.9)
    axs[2].plot([], [], color=OBS, lw=0.9, ls=(0, (1, 2)), label="setpoint (PID on)")
    axs[2].set_ylabel("Thermistor temperature (°C)", color=OBS)
    axs[3].plot(d.index, d["U17.Pressure (psi)"], color=BRONZE, lw=1.3, label="pre solenoid (P1)")
    axs[3].plot(d.index, d["U14.Pressure (psi)"], color=FOREST, lw=1.3, label="post solenoid (P0)")
    axs[3].set_ylabel("Pressure (psi)", color=OBS)
    axs[4].plot(d.index, d["rail_med"], color=FOREST, lw=1.3, label="heater supply rail (median of 6 INA monitors)")
    axs[4].set_ylabel("Supply rail (V)", color=OBS)
    axs[5].plot(d.index, d["U11.CH6 FUSE_IMON"], color=GRASS, lw=1.3, label="e-fuse current monitor (ADC volts; scale not calibrated)")
    axs[5].set_ylabel("Fuse IMON (V)", color=OBS)
    axs[6].plot(d.index, d["fuseT_c"], color=BRONZE, lw=1.3, label="e-fuse die temperature (TPS16851A TEMP pin, ±4 °C)")
    axs[6].set_ylabel("Fuse temperature (°C)", color=OBS)
    for ax in axs[:3]: headroom(ax)
    for ax in axs[3:]: headroom(ax, 0.15)
    # trips (state change to non-zero) and e-fuse cut
    first = True
    for k, n, ref, c, ls in H3:
        tr = raw[f"{k}.trip"].fillna(0); on = raw.index[(tr > 0) & (tr.shift(1).fillna(0) == 0)]
        for tt in on:
            for ax in axs: ax.axvline(tt, color=c if c != BRONZE else "#9a7b3f", lw=0.9, ls="-", alpha=0.55)
            axs[1].plot([tt], [axs[1].get_ylim()[1] * 0.96], marker="v", color=OBS, ms=6, ls="none",
                        label="heater trip (sensor fault / over-temp)" if first else None); first = False
    pg = raw["gpio.FUSE_PG"]
    if (pg == 0).any() and pg.iloc[0] == 1:
        tc = pg.index[pg == 0][0]
        for ax in axs: ax.axvline(tc, color=OBS, lw=1.2, ls=(0, (4, 3)))
        axs[0].annotate("e-fuse power-good lost", (tc, 1), xycoords=("data", "axes fraction"), xytext=(4, -12), textcoords="offset points", fontsize=9)
    day = ts.strftime("%Y-%m-%d")
    finish(fig, axs, f"Heater, pressure and e-fuse detail, {day} {ts:%H:%M}–{te:%H:%M}",
           f"Nebulizer control board v1 bench run · 1 s means (power: 10 s mean) · host local time, not UTC · "
           f"triangles and thin vertical lines = heater trips",
           f"Source: {os.path.basename(path)} (bridge.py CSV, observed). Fuse temperature is shown only while the supply rail is present.",
           ts, "%H:%M")
    os.makedirs(OUT, exist_ok=True)
    out = os.path.join(OUT, os.path.basename(path).replace(".csv", f"{tag}_detail.png"))
    fig.savefig(out, dpi=160, facecolor=MIST); plt.close(fig); return out


def burst(path, t0, t1, tag="_cut"):
    """Full-rate (no averaging) close-up of the e-fuse cut."""
    d = load(path).loc[t0:t1]
    fig, axs = plt.subplots(5, 1, figsize=(12, 12), sharex=True, facecolor=MIST,
                            gridspec_kw={"height_ratios": [1.3, 0.9, 0.9, 0.9, 0.7], "hspace": 0.13})
    for ax in axs: style(ax)
    for k, n, ref, c, ls in H3: axs[0].plot(d.index, d[f"{ref}.Current (mA)"], color=c, ls=ls, lw=1.1, label=n)
    axs[0].set_ylabel("Heater current (mA)\nunaveraged", color=OBS)
    for k, n, ref, c, ls in H3: axs[1].plot(d.index, d[f"{k}.duty_pct"], color=c, ls=ls, lw=1.2, label=n)
    axs[1].set_ylabel("Heater duty (%)", color=OBS)
    axs[2].fill_between(d.index, d["rail_min"], d["rail_max"], color=SAGE, alpha=0.35, lw=0, label="range across the 6 INA monitors")
    axs[2].plot(d.index, d["rail_max"], color=FOREST, lw=1.2, label="highest")
    axs[2].plot(d.index, d["rail_min"], color=BRONZE, lw=1.2, label="lowest")
    axs[2].set_ylabel("Supply rail (V)", color=OBS)
    axs[3].plot(d.index, d["U11.CH6 FUSE_IMON"], color=GRASS, lw=1.2, label="e-fuse current monitor (ADC volts)")
    axs[3].set_ylabel("Fuse IMON (V)", color=OBS)
    axs[4].step(d.index, d["gpio.FUSE_PG"] + 0.05, where="post", color=FOREST, lw=1.4, label="PG (power good), 1 = ok")
    axs[4].step(d.index, d["gpio.FUSE_FLT"] - 1.25, where="post", color=BRONZE, lw=1.4, label="FLT (fault, active low), 1 = ok")
    axs[4].set_yticks([-1.2, 0.05, ]); axs[4].set_yticklabels(["FLT", "PG"]); axs[4].set_ylim(-1.6, 1.6)
    for ax in axs[:4]: headroom(ax, 0.22)
    tc = d.index[d["gpio.FUSE_PG"] == 0]
    if len(tc):
        for ax in axs: ax.axvline(tc[0], color=OBS, lw=1.2, ls=(0, (4, 3)))
        axs[0].annotate(f"PG low {tc[0]:%H:%M:%S}", (tc[0], 1), xycoords=("data", "axes fraction"), xytext=(4, -12), textcoords="offset points", fontsize=9)
    ts = d.index[0]
    finish(fig, axs, f"E-fuse cut at full sampling rate, {ts:%Y-%m-%d} {ts:%H:%M:%S}–{d.index[-1]:%H:%M:%S}",
           "Nebulizer control board v1 bench run · every telemetry row (about 10 per second), no averaging · host local time, not UTC",
           f"Source: {os.path.basename(path)} (bridge.py CSV, observed). Current samples are instantaneous reads of PWM-driven heaters.", ts, "%H:%M:%S")
    out = os.path.join(OUT, os.path.basename(path).replace(".csv", f"{tag}.png"))
    fig.savefig(out, dpi=160, facecolor=MIST); plt.close(fig); return out


if __name__ == "__main__":
    import warnings; warnings.filterwarnings("ignore")
    a, b = "logs/nebulizer_20261123_210109.csv", "logs/nebulizer_20261123_212722.csv"
    print(detail(a)); print(detail(a, "2026-11-23 21:14:30", "2026-11-23 21:24:00", "_21-15-to-21-24"))
    print(detail(b)); print(burst(b, "2026-11-23 21:35:40", "2026-11-23 21:36:20"))
