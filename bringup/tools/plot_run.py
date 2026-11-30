#!/usr/bin/env python3
"""Flow, pressure, heater duty/power and thermistor temps over time. usage: tools/plot_run.py [csv] [out.png]"""
import sys, glob, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd

INA = {"U9": "reg", "U12": "nozzle", "U15": "extra1", "U10": "extra2", "U13": "extra3", "U16": "extra4"}
NAME = {"reg": "Reg", "nozzle": "Nozzle", "extra1": "Extra 1", "extra2": "Extra 2", "extra3": "Extra 3", "extra4": "Extra 4"}
COL = {"reg": "#1C2C26", "nozzle": "#DABA89", "extra1": "#628C7D", "extra2": "#275F4B", "extra3": "#4A90A4", "extra4": "#A05A2C"}
src = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob("logs/*.csv"), key=os.path.getmtime)
out = sys.argv[2] if len(sys.argv) > 2 else "analysis/plots/run_overview.png"
d = pd.read_csv(src, low_memory=False)
d["t"] = pd.to_datetime(d["host_iso"]); d = d.drop_duplicates("host_iso").set_index("t").sort_index()
s = (d.index - d.index[0]).total_seconds()
num = lambda c: pd.to_numeric(d[c], errors="coerce")
T = {n: num(f"{n}.T_c").mask((num(f"{n}.T_ok") == 0) | ~num(f"{n}.T_c").between(-20, 150)) for n in INA.values()}
P = {n: num(f"{r}.Power (W)") for r, n in INA.items()}
D = {n: num(f"{n}.duty_pct") for n in INA.values()}
fig, ax = plt.subplots(4, 1, figsize=(11, 10), sharex=True, gridspec_kw={"height_ratios": [1.2, 1.2, 1.6, 1.8]})
ax[0].plot(s, num("J6.Flow (ml/min)"), color="#275F4B", lw=1.2); ax[0].set_ylabel("flow (mL/min)")
ax[1].plot(s, num("U14.Pressure (psi)"), color="#1C2C26", lw=1.2, label="U14")
ax[1].plot(s, num("U17.Pressure (psi)"), color="#4A90A4", lw=1.2, label="U17"); ax[1].set_ylabel("pressure (psi)"); ax[1].legend(frameon=False, ncol=2, fontsize=8)
for n in P:
    if D[n].fillna(0).max() > 0 or P[n].fillna(0).max() > 0.5: ax[2].plot(s, P[n], color=COL[n], lw=1.2, label=NAME[n])
ax[2].set_ylabel("heater power (W)"); ax[2].legend(frameon=False, ncol=3, fontsize=8)
for n in T:
    if T[n].notna().any(): ax[3].plot(s, T[n], color=COL[n], lw=1.2, label=NAME[n])
ax[3].plot(s, num("J6.Temperature (C)"), color="#999", lw=1, ls="--", label="Flow sensor")
ax[3].set_ylabel("temperature (°C)"); ax[3].set_xlabel("seconds"); ax[3].legend(frameon=False, ncol=4, fontsize=8)
for a in ax: a.spines["top"].set_visible(False); a.spines["right"].set_visible(False)
fig.suptitle(os.path.basename(src)); fig.tight_layout(); fig.savefig(out, dpi=140)
print(out, f"{s[-1]:.0f}s", "flow max", num("J6.Flow (ml/min)").max(), "P max", {k: v.max() for k, v in P.items()})
