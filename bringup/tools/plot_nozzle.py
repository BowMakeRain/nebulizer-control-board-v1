#!/usr/bin/env python3
"""Nozzle temperature and post-solenoid pressure (U14) over the solenoid on-time (U14 > 5 psi), 15 s buffer either side.
usage: tools/plot_nozzle.py <csv> [<csv>...] -> analysis/plots/nozzle_solenoid.png"""
import sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
fs = sys.argv[1:]
fig, axs = plt.subplots(2, len(fs), figsize=(7 * len(fs), 6), sharex="col", squeeze=False, gridspec_kw={"height_ratios": [1, 1.4]})
for j, f in enumerate(fs):
    d = pd.read_csv(f, low_memory=False); d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("t").set_index("t").sort_index()
    n = lambda c: pd.to_numeric(d[c], errors="coerce")
    p = n("U14.Pressure (psi)"); on = p[p > 5].index; t0, t1 = on[0], on[-1]
    s = (d.index - t0).total_seconds(); end = (t1 - t0).total_seconds(); m = (s > -15) & (s < end + 15)
    T = n("nozzle.T_c").mask((n("nozzle.T_ok") == 0) | ~n("nozzle.T_c").between(-20, 150))
    q, a = axs[:, j]
    q.plot(s[m], p[m], color="#1C2C26", lw=1.4); q.set_ylabel("post-solenoid pressure (psi)"); q.set_title(f.split("/")[-1], fontsize=9)
    a.plot(s[m], T[m], color="#DABA89", lw=1.6); a.set_ylabel("nozzle temperature (°C)"); a.set_xlabel("seconds from solenoid open")
    for x in (q, a):
        x.axvspan(0, end, color="#628C7D", alpha=.12); x.spines["top"].set_visible(False); x.spines["right"].set_visible(False)
    print(f, f"on {end:.0f}s; nozzle at open {T[m & (s<=0)].dropna().iloc[-1]:.1f}, min {T[m].min():.1f}, at close {T[m & (s<=end)].dropna().iloc[-1]:.1f}")
fig.tight_layout(); fig.savefig("analysis/plots/nozzle_solenoid.png", dpi=140)
