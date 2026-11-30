#!/usr/bin/env python3
"""Container ambient air temperature (SHT45, U4) over the whole recording. usage: tools/plot_ambient.py <csv> [<csv>...] -> analysis/plots/ambient_temp.png"""
import sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import pandas as pd
fs = sys.argv[1:]
fig, axs = plt.subplots(1, len(fs), figsize=(6.5 * len(fs), 3.8), squeeze=False)
for ax, f in zip(axs[0], fs):
    d = pd.read_csv(f, low_memory=False); d["t"] = pd.to_datetime(d["host_iso"])
    d = d.drop_duplicates("t").set_index("t").sort_index()
    T = pd.to_numeric(d["U4.Temperature (C)"], errors="coerce"); s = (d.index - d.index[0]).total_seconds()
    ax.plot(s, T, color="#DABA89", lw=1.6); ax.set_xlabel("seconds"); ax.set_ylabel("container air temperature (°C)"); ax.set_title(f.split("/")[-1], fontsize=9)
    ax.spines["top"].set_visible(False); ax.spines["right"].set_visible(False)
    print(f, f"{s[-1]:.0f}s", T.min(), T.max(), T.notna().sum())
fig.tight_layout(); fig.savefig("analysis/plots/ambient_temp.png", dpi=140)
