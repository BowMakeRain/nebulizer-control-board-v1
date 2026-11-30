#!/usr/bin/env python3
"""Extra 1 (tank) temp/duty/power around the first solenoid trigger. No solenoid column is logged, so the trigger = first U14 pressure > 5 psi.
usage: tools/plot_sol.py <csv> [<csv>...]  -> analysis/plots/extra1_solenoid.png"""
import sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
fs = sys.argv[1:]
fig, axs = plt.subplots(4, len(fs), figsize=(6.5 * len(fs), 10), sharex="col", squeeze=False, gridspec_kw={"height_ratios": [1.3, 2, 1, 1]})
for j, f in enumerate(fs):
    d = pd.read_csv(f, low_memory=False); d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("t").set_index("t").sort_index()
    n = lambda c: pd.to_numeric(d[c], errors="coerce")
    p = n("U14.Pressure (psi)"); trig = p[p > 5].index[0]
    s = (d.index - trig).total_seconds()
    T = n("extra1.T_c").mask((n("extra1.T_ok") == 0) | ~n("extra1.T_c").between(-20, 150))
    m = (s > -30) & (s < 40)
    q, a, b, c = axs[:, j]
    q.plot(s[m], p[m], color="#1C2C26", lw=1.4, label="U14 post-solenoid"); q.plot(s[m], n("U17.Pressure (psi)")[m], color="#4A90A4", lw=1.2, label="U17"); q.set_ylabel("pressure (psi)"); q.legend(frameon=False, fontsize=8); q.set_title(f.split("/")[-1], fontsize=9)
    a.plot(s[m], T[m], color="#628C7D", lw=1.6); a.set_ylabel("Extra 1 temp (°C)")
    b.plot(s[m], n("extra1.duty_pct")[m], color="#1C2C26", lw=1.2); b.set_ylabel("duty (%)")
    c.plot(s[m], n("U15.Power (W)")[m], color="#A05A2C", lw=1.2); c.set_ylabel("power (W)"); c.set_xlabel("seconds from solenoid open")
    for x in (q, a, b, c): x.axvline(0, color="#030200", ls="--", lw=1); x.spines["top"].set_visible(False); x.spines["right"].set_visible(False)
    print(f, "trigger at", trig, "temp before/after:", T[m & (s < 0)].dropna().iloc[-1], T[m].dropna().iloc[-1], "min", T[m].min())
fig.tight_layout(); fig.savefig("analysis/plots/extra1_solenoid.png", dpi=140)
