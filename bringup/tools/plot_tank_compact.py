#!/usr/bin/env python3
"""One compact plot of the air-tank heater around post-solenoid pressure events, with the idle time between events removed.

usage: tools/plot_tank_compact.py [--logs logs] [--thresh 20] [--gap 60] [--pre 20] [--post 40]
Events = post-solenoid pressure (P0 / U14) above thresh psi. Pulses closer than --gap seconds are one block; each block is
shown from --pre s before the first pulse to --post s after the last, clipped at an e-fuse power cut. Blocks are placed back to
back on one axis (short break marks between them); tick labels are wall-clock time so every point can be traced to the CSV.
"""
import argparse, glob, os, sys, warnings
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from plot_tank_events import load, events, style, FOREST, GRASS, SAGE, BRONZE, ICE, MIST, CLOUD, OBS

warnings.filterwarnings("ignore")

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default="logs"); ap.add_argument("--thresh", type=float, default=20)
    ap.add_argument("--gap", type=int, default=60); ap.add_argument("--pre", type=int, default=20); ap.add_argument("--post", type=int, default=40)
    ap.add_argument("--out", default="analysis/plots/tank_events_compact.png")
    a = ap.parse_args()
    BREAK = 8                                              # visual gap between blocks, seconds
    blocks = []
    for f in sorted(glob.glob(os.path.join(a.logs, "nebulizer_*.csv"))):
        if sum(1 for _ in open(f)) < 101: continue
        r = load(f)
        evs = events(r, a.thresh, 15)
        if not evs: continue
        pgl = np.flatnonzero((r["gpio.FUSE_PG"] < 0.5).values); cut = int(pgl[0]) if len(pgl) else len(r)
        grp = [list(evs[0])]
        for s, e in evs[1:]:
            if s - grp[-1][1] <= a.gap: grp[-1][1] = e
            else: grp.append([s, e])
        for s, e in grp:
            blocks.append((r, max(0, s - a.pre), min(e + a.post, cut, len(r))))
    n = len(blocks)
    fig, axs = plt.subplots(4, 1, figsize=(15, 10), sharex=True, facecolor=MIST,
                            gridspec_kw={"height_ratios": [0.7, 1.2, 0.9, 1.2], "hspace": 0.1})
    for ax in axs: style(ax)
    x0, ticks, tlabels, edges = 0.0, [], [], []
    for i, (r, s, e) in enumerate(blocks):
        w = r.iloc[s:e]; x = x0 + np.arange(len(w)); hi = (w["U14.Pressure (psi)"] > a.thresh).values
        for ax in axs:
            ax.fill_between(x, 0, 1, where=hi, transform=ax.get_xaxis_transform(), color=ICE, alpha=0.8, lw=0, step="mid")
        axs[0].plot(x, w["U14.Pressure (psi)"], color=FOREST, lw=1.3, label="post solenoid (P0)" if i == 0 else None)
        axs[1].plot(x, w["P_tank"], color=FOREST, lw=1.3)
        axs[2].plot(x, w["extra1.duty_pct"], color=GRASS, lw=1.3)
        axs[3].plot(x, w["extra1.T_c"], color=SAGE, lw=1.4, label="Extra 1" if i == 0 else None)
        axs[3].plot(x, w["extra2.T_c"], color=GRASS, lw=1.4, ls="--", label="Extra 2" if i == 0 else None)
        axs[3].plot(x, w["extra1.sp_c"].where(w["extra1.mode"].round() == 2), color=OBS, lw=0.9, ls=(0, (1, 2)), label="setpoint" if i == 0 else None)
        tr = w["extra1.trip"].fillna(0); on = np.flatnonzero(((tr > 0) & (tr.shift(1).fillna(0) == 0)).values)
        if len(on):
            axs[2].plot(x[on], np.full(len(on), 97.0), marker="v", color=OBS, ms=7, ls="none", label="tank heater trip" if i == 0 else None)
        for k in range(0, len(w), 60):                      # wall-clock ticks every 60 s
            ticks.append(x[k]); tlabels.append(f"{w.index[k]:%H:%M:%S}")
        edges.append((x0, x0 + len(w)))
        x0 += len(w) + BREAK
    for j, (lo, hi) in enumerate(edges):
        for ax in axs:
            ax.axvline(lo, color=SAGE, lw=0.8)
            if j: ax.axvspan(edges[j - 1][1], lo, color=CLOUD, alpha=0.9, lw=0)       # the removed time
    for j, (lo, hi) in enumerate(edges):
        axs[0].text((lo + hi) / 2, 1.04, f"block {j + 1}", transform=axs[0].get_xaxis_transform(), ha="center", fontsize=9, color=OBS)
    axs[0].set_ylabel("Post-solenoid\npressure (psi)", color=OBS); axs[1].set_ylabel("Tank heater power (W)\n10 s mean", color=OBS)
    axs[2].set_ylabel("Tank duty (%)", color=OBS); axs[3].set_ylabel("Tank thermistor (°C)", color=OBS)
    axs[1].set_ylim(bottom=0); axs[2].set_ylim(-3, 103)
    lo, hi = axs[3].get_ylim(); axs[3].set_ylim(lo, hi + 0.14 * (hi - lo))       # headroom so the legend clears the setpoint line
    for ax in axs:
        if ax.get_legend_handles_labels()[0]: ax.legend(loc="upper left", ncol=4, fontsize=8.5, frameon=False, labelcolor=OBS)
    axs[-1].set_xticks(ticks); axs[-1].set_xticklabels(tlabels, rotation=45, ha="right", fontsize=8)
    axs[-1].set_xlim(-2, x0 - BREAK + 2)
    axs[-1].set_xlabel("Host local time (HH:MM:SS), idle time between blocks removed", color=OBS)
    fig.text(0.06, 0.975, "Air-tank heater power, duty cycle and thermistors around post-solenoid pressure events", fontsize=14, fontweight="bold", color=OBS)
    fig.text(0.06, 0.953, f"Blue shading = post-solenoid pressure above {a.thresh:g} psi · {n} blocks placed back to back, grey bands = removed time · "
             f"each block runs {a.pre} s before to {a.post} s after its pressure pulses · 1 s means, power 10 s mean", fontsize=9.5, color=GRASS)
    fig.text(0.06, 0.012, "Source: logs/nebulizer_20261123_210109.csv and _212722.csv (bridge.py CSV, observed). Blocks end at the 21:35:58 e-fuse power cut. "
             "Triangles mark tank heater trips.", fontsize=8, color=OBS)
    fig.subplots_adjust(left=0.07, right=0.99, top=0.91, bottom=0.12)
    os.makedirs(os.path.dirname(a.out), exist_ok=True); fig.savefig(a.out, dpi=160, facecolor=MIST)
    print(a.out, f"{n} blocks:", [(f"{b[0].index[b[1]]:%H:%M:%S}", f"{b[0].index[b[2] - 1]:%H:%M:%S}") for b in blocks])
