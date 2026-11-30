#!/usr/bin/env python3
"""Heater power and temperature over a recorded pulse. usage: tools/plot_pulse.py <csv> [out.png]"""
import sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

INA = {"U9": "reg", "U12": "nozzle", "U15": "extra1", "U10": "extra2", "U13": "extra3", "U16": "extra4"}
NAME = {"reg": "Reg", "nozzle": "Nozzle", "extra1": "Extra 1", "extra2": "Extra 2", "extra3": "Extra 3", "extra4": "Extra 4"}
COL = {"reg": "#1C2C26", "nozzle": "#DABA89", "extra1": "#628C7D", "extra2": "#275F4B", "extra3": "#4A90A4", "extra4": "#A05A2C"}
src = sys.argv[1]; out = sys.argv[2] if len(sys.argv) > 2 else "analysis/plots/pulse_power.png"
d = pd.read_csv(src, low_memory=False)
d["t"] = pd.to_datetime(d["host_iso"]); d = d.drop_duplicates("host_iso").set_index("t").sort_index().copy()
num = lambda c: pd.to_numeric(d[c], errors="coerce")
P = pd.DataFrame({n: num(f"{r}.Power (W)") for r, n in INA.items()})
T = pd.DataFrame({n: num(f"{n}.T_c").mask((num(f"{n}.T_ok") == 0) | ~num(f"{n}.T_c").between(-20, 150)) for n in INA.values()})
tot = P.sum(axis=1, min_count=1)
duty = pd.DataFrame({n: num(f"{n}.duty_pct") for n in INA.values()}).max(axis=1)
on = duty > 0
t0 = (duty[on].index[0] if on.any() else d.index[0]) - pd.Timedelta(seconds=2)
t1 = (duty[on].index[-1] if on.any() else d.index[-1]) + pd.Timedelta(seconds=3)
m = (d.index >= t0) & (d.index <= t1); s = (d.index - t0).total_seconds()[m]

fig, (a, b) = plt.subplots(2, 1, figsize=(8, 6), sharex=True, gridspec_kw={"height_ratios": [3, 2]})
for n in P:
    a.plot(s, P[n][m], color=COL[n], lw=1.4, label=NAME[n])
a.plot(s, tot[m], color="#030200", lw=2.2, label="Total")
pk = tot[m].max(); a.annotate(f"peak {pk:.0f} W", (s[list(tot[m]).index(pk)], pk), xytext=(14, -14), textcoords="offset points", weight="bold")
a2 = a.twinx(); a2.step(s, on[m].astype(int), where="post", color="#030200", lw=1, ls="--", alpha=.6); a2.set_ylim(0, 1.05); a2.set_yticks([0, 1]); a2.set_yticklabels(["off", "on"])
a.set_ylabel("power (W)"); a.legend(ncol=1, fontsize=8, frameon=False, loc="center left", bbox_to_anchor=(0.0, 0.5))
for n in T:
    if T[n][m].notna().any(): b.plot(s, T[n][m], color=COL[n], lw=1.4, label=NAME[n])
b.set_ylabel("temperature (°C)"); b.set_xlabel("seconds"); b.legend(ncol=2, fontsize=8, frameon=False, loc="upper left")
for ax in (a, b, a2):
    ax.spines["top"].set_visible(False)
fig.tight_layout(); fig.savefig(out, dpi=150)
print(f"peak total {pk:.1f} W; temps start->end:", {NAME[n]: (round(T[n][m].dropna().iloc[0], 1), round(T[n][m].dropna().iloc[-1], 1)) for n in T if T[n][m].notna().any()})
