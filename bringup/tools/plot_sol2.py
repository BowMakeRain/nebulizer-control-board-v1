#!/usr/bin/env python3
"""2 min after first solenoid open (trigger = first U14 > 5 psi), 15 s buffer before. Post-solenoid pressure, Extra 1 + Extra 2 temps, Extra 1 heater power.
usage: tools/plot_sol2.py <csv> [<csv>...] -> analysis/plots/tank_after_solenoid.png"""
import sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
fs = sys.argv[1:]
fig, axs = plt.subplots(3, len(fs), figsize=(7 * len(fs), 8), sharex=True, squeeze=False, gridspec_kw={"height_ratios": [1.2, 2, 1.2]})
for j, f in enumerate(fs):
    d = pd.read_csv(f, low_memory=False); d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("t").set_index("t").sort_index()
    n = lambda c: pd.to_numeric(d[c], errors="coerce")
    p = n("U14.Pressure (psi)"); trig = p[p > 5].index[0]
    s = (d.index - trig).total_seconds(); m = (s > -15) & (s < 135)
    q, a, c = axs[:, j]
    q.plot(s[m], p[m], color="#1C2C26", lw=1.4); q.set_ylabel("post-solenoid pressure (psi)"); q.set_title(f.split("/")[-1], fontsize=9)
    for ch, col, nm in (("extra1", "#628C7D", "Extra 1"), ("extra2", "#275F4B", "Extra 2")):
        T = n(f"{ch}.T_c").mask((n(f"{ch}.T_ok") == 0) | ~n(f"{ch}.T_c").between(-20, 150))
        a.plot(s[m], T[m], color=col, lw=1.4, label=nm)
    a.set_ylabel("tank temperature (°C)"); a.legend(frameon=False)
    c.plot(s[m], n("U15.Power (W)")[m], color="#A05A2C", lw=1.2); c.set_ylabel("Extra 1 heater power (W)"); c.set_xlabel("seconds from solenoid open")
    for x in (q, a, c): x.axvline(0, color="#030200", ls="--", lw=1); x.set_xlim(-15, 135); x.spines["top"].set_visible(False); x.spines["right"].set_visible(False)
fig.tight_layout(); fig.savefig("analysis/plots/tank_after_solenoid.png", dpi=140)
