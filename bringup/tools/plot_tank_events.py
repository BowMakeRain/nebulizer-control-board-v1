#!/usr/bin/env python3
"""Air-tank heater behaviour around every post-solenoid pressure event (P0 / U14 above a threshold).

usage: tools/plot_tank_events.py [--logs logs] [--thresh 20] [--merge 15] [--pre 60] [--post 180]
Events = runs of post-solenoid pressure > thresh psi, merged if gaps < merge s. One column per event; rows are
tank heater power, duty cycle, and the two tank thermistors (Extra 1 / Extra 2). Prints a metrics table.
"""
import argparse, glob, os, warnings
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

warnings.filterwarnings("ignore")
FOREST, GRASS, SAGE, BRONZE, ICE, MIST, CLOUD, OBS = "#1C2C26", "#275F4B", "#628C7D", "#DABA89", "#BAF7FF", "#F5F5F1", "#E0DED7", "#030200"


def load(path):
    d = pd.read_csv(path, low_memory=False)
    d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("host_iso").set_index("t").sort_index()
    n = d.drop(columns=[c for c in d.columns if d[c].dtype == object]).apply(pd.to_numeric, errors="coerce")
    for k in ("extra1", "extra2"):
        n[f"{k}.T_c"] = n[f"{k}.T_c"].mask(~n[f"{k}.T_c"].between(-20, 150) | (n[f"{k}.T_ok"] == 0))
    r = n.resample("1s").mean()
    r["P_tank"] = r["U15.Power (W)"].rolling(10, min_periods=1, center=True).mean()      # PWM-sampled -> 10 s mean
    r["T_tank"] = r[["extra1.T_c", "extra2.T_c"]].max(axis=1)                              # hotter of the two (firmware now uses this too)
    return r


def events(r, thresh, merge):
    hi = (r["U14.Pressure (psi)"] > thresh).values
    idx = np.flatnonzero(np.diff(np.r_[0, hi.astype(int), 0])); segs = list(zip(idx[::2], idx[1::2] - 1))
    out = []
    for a, b in segs:
        if out and a - out[-1][1] <= merge: out[-1] = (out[-1][0], b)
        else: out.append((a, b))
    return out


def style(ax):
    ax.set_facecolor(MIST)
    for s in ("top", "right"): ax.spines[s].set_visible(False)
    for s in ("left", "bottom"): ax.spines[s].set_color(SAGE)
    ax.grid(True, color=CLOUD, lw=0.7); ax.tick_params(colors=OBS, labelsize=8)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default="logs"); ap.add_argument("--thresh", type=float, default=20)
    ap.add_argument("--merge", type=int, default=15); ap.add_argument("--pre", type=int, default=60); ap.add_argument("--post", type=int, default=180)
    ap.add_argument("--out", default="analysis/plots/tank_events.png")
    a = ap.parse_args()
    ev = []
    for f in sorted(glob.glob(os.path.join(a.logs, "nebulizer_*.csv"))):
        if sum(1 for _ in open(f)) < 101: continue
        r = load(f)
        evs = events(r, a.thresh, a.merge)
        pgl = np.flatnonzero((r["gpio.FUSE_PG"] < 0.5).values); cut = int(pgl[0]) if len(pgl) else len(r)   # e-fuse power cut ends the window
        for i, (s, e) in enumerate(evs):
            nxt = evs[i + 1][0] if i + 1 < len(evs) else len(r)
            ev.append((os.path.basename(f)[20:26], r, s, e, min(e + a.post, nxt, cut)))
    n = len(ev)
    fig, axs = plt.subplots(3, n, figsize=(2.6 * n + 1.2, 8.2), sharey="row", facecolor=MIST, gridspec_kw={"hspace": 0.12, "wspace": 0.08})
    rows = []
    for j, (tag, r, s, e, end) in enumerate(ev):
        w = r.iloc[max(0, s - a.pre): end]
        x = (w.index - r.index[s]).total_seconds()
        for ax in axs[:, j]:
            style(ax); ax.axvspan(0, e - s, color=ICE, alpha=0.8, lw=0); ax.axvline(0, color=SAGE, lw=0.6); ax.axvline(e - s, color=SAGE, lw=0.6)
        axs[0, j].plot(x, w["P_tank"], color=FOREST, lw=1.3)
        axs[1, j].plot(x, w["extra1.duty_pct"], color=GRASS, lw=1.3)
        axs[2, j].plot(x, w["extra1.T_c"], color=SAGE, lw=1.3, label="Extra 1")
        axs[2, j].plot(x, w["extra2.T_c"], color=GRASS, lw=1.3, ls="--", label="Extra 2")
        axs[2, j].plot(x, w["extra1.sp_c"].where(w["extra1.mode"].round() == 2), color=OBS, lw=0.8, ls=(0, (1, 2)), label="setpoint")
        t0 = r.index[s]
        axs[0, j].set_title(f"{t0:%H:%M:%S}\npost-solenoid high {e - s + 1:d} s", fontsize=9, color=OBS)
        axs[2, j].set_xlim(-a.pre, end - s); axs[2, j].set_xlabel("s from event start", fontsize=8, color=OBS)
        # metrics
        base = r["P_tank"].iloc[max(0, s - a.pre):s].median()
        win = r.iloc[s:end]
        extra_J = float((win["P_tank"] - base).clip(lower=0).sum())          # 1 s samples
        T0 = r["T_tank"].iloc[max(0, s - 5):s + 1].mean(); Tmin = win["T_tank"].min()
        rows.append(dict(event=f"{t0:%H:%M:%S}", flow_s=e - s + 1, base_W=base, peak_W=win["P_tank"].max(), mean_W=win["P_tank"].mean(),
                         duty_max_pct=win["extra1.duty_pct"].max(), T_start=T0, T_min=Tmin, dip_C=T0 - Tmin, t_to_min_s=(win["T_tank"].idxmin() - t0).total_seconds(),
                         extra_kJ=extra_J / 1000, window_s=len(win)))
    axs[0, 0].set_ylabel("Tank heater power (W)\n10 s mean", color=OBS, fontsize=9)
    axs[1, 0].set_ylabel("Tank duty (%)", color=OBS, fontsize=9)
    axs[2, 0].set_ylabel("Tank thermistor (°C)", color=OBS, fontsize=9)
    axs[2, 0].legend(fontsize=7.5, frameon=False, loc="lower left")
    fig.text(0.02, 0.975, "Air-tank heater power, duty cycle and thermistors around each post-solenoid pressure event", fontsize=14, fontweight="bold", color=OBS)
    fig.text(0.02, 0.952, f"Shaded = post-solenoid pressure (P0) above {a.thresh:g} psi · {n} events from the runs that had gas flow · 1 s means, power 10 s mean · host local time",
             fontsize=9.5, color=GRASS)
    fig.text(0.02, 0.01, "Source: logs/nebulizer_20261123_210109.csv and _212722.csv (bridge.py CSV, observed). Runs 20:17–20:56 had no post-solenoid pressure.", fontsize=8, color=OBS)
    fig.subplots_adjust(left=0.06, right=0.995, top=0.90, bottom=0.07)
    os.makedirs(os.path.dirname(a.out), exist_ok=True); fig.savefig(a.out, dpi=150, facecolor=MIST)
    m = pd.DataFrame(rows).round(1); m.to_csv(a.out.replace(".png", "_metrics.csv"), index=False)
    print(m.to_string(index=False))
