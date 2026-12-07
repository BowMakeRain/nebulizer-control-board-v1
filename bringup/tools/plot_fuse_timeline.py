"""Single full time-series plot of a tools/fuse_test.py run."""
import csv, glob, sys, os
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
S = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob('logs/fuse_test_*.csv'), key=os.path.getmtime)[-1]
f = lambda x: float(x) if x not in ('', 'None', None) else float('nan')
rows = list(csv.DictReader(open(S)))
t = np.array([f(r['t']) for r in rows]); lab = [r['label'] for r in rows]
col = lambda k: np.array([f(r[k]) for r in rows])
NM = ['reg', 'nozzle', 'air tank', 'air tank sensor 2']; HC = ['tab:red', 'tab:blue', 'tab:green', 'gray']
PH = {'A': 'A idle', 'B': 'B motor drv en', 'C': 'C solenoid', 'D': 'D motor+sol', 'E': 'E motor cmd', 'F': 'F motor cmd+sol',
      'G': 'G single heater pulses (reg / nozzle / tank x5 each)', 'H': 'H reset + pulse', 'I': 'I reset + pulse, motor drv en'}
fig, ax = plt.subplots(4, 1, figsize=(26, 15), sharex=True, gridspec_kw=dict(height_ratios=[2.2, 1.3, 2.2, 1.3]))
ax[0].plot(t, col('vbus'), 'k', lw=1, label='rail V (INA740 U9)')
pg = col('pg'); ax[0].fill_between(t, 0, 50, where=pg == 0, color='red', alpha=.25, step='post', label='FUSE_PG low (the 0.5 s cut of each reset)')
ax[0].set_ylabel('rail V'); ax[0].set_ylim(0, 52); ax[0].legend(loc='lower left', ncol=2)
for i in range(4): ax[1].plot(t, col(f'T{i}'), color=HC[i], lw=1.2, label=NM[i])
ax[1].set_ylabel('thermistors C'); ax[1].set_ylim(21, 24); ax[1].legend(ncol=4, loc='upper left', fontsize=8)
ax[1].text(0.995, 0.92, 'abort limit 40 C (axis zoomed: all stayed below 23 C)', transform=ax[1].transAxes, ha='right', va='top', fontsize=9, color='r')
for i in range(3):
    ax[2].plot(t, col(f'pw{i}'), color=HC[i], lw=1, marker='.', ms=3, label=f'{NM[i]} power')
ax[2].set_ylabel('heater power W (INA740)'); ax[2].legend(ncol=3, loc='upper left')
on = np.zeros(len(t), bool)
for i in range(4): on |= col(f'duty{i}') > 0
ax[3].fill_between(t, 0, 1, where=on, color='orange', step='post'); ax[3].set_yticks([]); ax[3].set_ylabel('heater commanded on')
ax[3].set_xlabel('time from start of test (s)')
# phase bands
cur = None; start = t[0]; spans = []
for tt, l in zip(list(t) + [t[-1]], lab + ['z']):
    k = l[0]
    if k != cur:
        if cur: spans.append((cur, start, tt))
        cur, start = k, tt
for k, a, b in spans:
    if k not in PH: continue
    for x in ax: x.axvline(a, color='k', lw=.6, ls=':')
    ax[0].text((a + b) / 2, 51.5, PH[k], ha='center', va='top', fontsize=8, rotation=0 if (b - a) > 40 else 90)
ax[0].set_title(f'E-fuse reset and heater pulse test, full run ({os.path.basename(S)}); 5 resets per configuration A-F, then 15 single pulses (G), then 10 resets with a pulse (H, I)', fontsize=11)
plt.tight_layout(); plt.savefig('analysis/plots/fuse_test_timeline.png', dpi=90)
