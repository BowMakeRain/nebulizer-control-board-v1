"""Plots for tools/fuse_test.py: full timeline, aligned overlays per test configuration, heater pulses per channel."""
import csv, glob, json, sys, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
S = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob('logs/fuse_test_*.csv'), key=os.path.getmtime)[-1]
tag = os.path.basename(S)[10:-4]
f = lambda x: float(x) if x not in ('', 'None', None) else float('nan')
rows = list(csv.DictReader(open(S)))
for r in rows:
    for k in r:
        if k != 'label': r[k] = f(r[k])
by = {}
for r in rows: by.setdefault(r['label'], []).append(r)
NAMES = ['reg', 'nozzle', 'air tank', 'tank 2 sensor']
HC = ['tab:red', 'tab:blue', 'tab:green', 'tab:gray']
OUT = 'analysis/plots'; os.makedirs(OUT, exist_ok=True)
CFG = {'A': 'A idle (motor off, solenoid off)', 'B': 'B motor driver enabled', 'C': 'C solenoid on', 'D': 'D motor driver enabled + solenoid',
       'E': 'E motor commanded 200 rpm (no motor fitted)', 'F': 'F motor commanded + solenoid', 'H': 'H heater pulse 50 ms after EN high',
       'I': 'I heater pulse after EN high, motor driver enabled'}

def en_edge(rs):
    for a, b in zip(rs, rs[1:]):
        if a['en'] == 0 and b['en'] == 1: return b['t']
    return None

def sel(k): return {l: rs for l, rs in by.items() if l[0] == k and not l.startswith('G_') and not l.startswith('start')}

# 1. full timeline
fig, ax = plt.subplots(5, 1, figsize=(16, 14), sharex=True)
t = np.array([r['t'] for r in rows])
ax[0].plot(t, [r['vbus'] for r in rows], 'k', lw=.8); ax[0].set_ylabel('rail V')
ax[1].plot(t, [r['pg'] for r in rows], 'g', lw=.8, label='PG'); ax[1].plot(t, [r['flt'] + 0.05 for r in rows], 'r', lw=.8, label='FLT (+0.05)'); ax[1].legend(loc='center right'); ax[1].set_ylabel('e-fuse')
for i in range(4): ax[2].plot(t, [r[f'T{i}'] for r in rows], color=HC[i], lw=1, label=NAMES[i])
ax[2].axhline(40, color='r', ls='--', lw=.8, label='abort 40 C'); ax[2].set_ylabel('thermistors C'); ax[2].legend(ncol=5, loc='center right')
for i in range(3): ax[3].plot(t, [r[f'duty{i}'] for r in rows], color=HC[i], lw=1, label=NAMES[i])
ax[3].set_ylabel('heater duty %'); ax[3].legend(loc='center right')
for i in range(3): ax[4].plot(t, [r[f'pw{i}'] for r in rows], color=HC[i], lw=1, marker='.', ms=2, label=NAMES[i])
ax[4].set_ylabel('heater power W'); ax[4].set_xlabel('s'); ax[4].legend(loc='center right')
# config bands
cur = None; start = 0
for r in rows + [dict(label='z', t=rows[-1]['t'])]:
    k = r['label'][0] if not r['label'].startswith('G_') else 'G'
    if k != cur:
        if cur and cur not in 'sz':
            for a in ax: a.axvspan(start, r['t'], color=plt.cm.tab10(ord(cur) % 10), alpha=.07)
            ax[0].text(start, ax[0].get_ylim()[1], cur, va='top', fontsize=9)
        cur, start = k, r['t']
ax[0].set_title(f'E-fuse / heater test, full timeline ({tag}); letters = test configuration (see aligned plots)', fontsize=10)
plt.tight_layout(); plt.savefig(f'{OUT}/fuse_test_timeline.png', dpi=100); plt.close()

# 2. reset configs A-F: overlay of the 5 trials, aligned to FUSE_EN high
fig, ax = plt.subplots(6, 3, figsize=(18, 20), sharex='col')
for ri, k in enumerate('ABCDEF'):
    tr = sel(k)
    for ti, (lab, rs) in enumerate(tr.items()):
        e = en_edge(rs)
        if e is None: continue
        tt = [r['t'] - e for r in rs]; c = plt.cm.viridis(ti / 5)
        ax[ri, 0].plot(tt, [r['vbus'] for r in rs], color=c, lw=1, label=lab.split('#')[1])
        ax[ri, 0].plot(tt, [r['pg'] * 5 for r in rs], color=c, lw=.6, ls=':')
        for i in range(4): ax[ri, 1].plot(tt, [r[f'T{i}'] for r in rs], color=HC[i], lw=.8, alpha=.7)
        ax[ri, 2].plot(tt, [r['imon_v'] * 1000 for r in rs], color=c, lw=1)
    ax[ri, 0].set_ylabel(CFG[k], fontsize=8); ax[ri, 0].legend(title='trial', fontsize=6, loc='lower right')
    ax[ri, 0].set_xlim(-0.8, 5); ax[ri, 1].set_ylim(15, 42); ax[ri, 1].axhline(40, color='r', ls='--', lw=.6)
ax[0, 0].set_title('rail V (solid), PG x5 (dotted)'); ax[0, 1].set_title('thermistors C (red reg, blue nozzle, green tank, gray tank-2)'); ax[0, 2].set_title('e-fuse IMON (mV)')
for c in range(3): ax[-1, c].set_xlabel('s from FUSE_EN high (reset at t=0, cut = -0.5..0 s)')
fig.suptitle('E-fuse resets, trials of the same configuration aligned at FUSE_EN high', y=0.995)
plt.tight_layout(); plt.savefig(f'{OUT}/fuse_test_resets_aligned.png', dpi=100); plt.close()

# 3. H / I: reset + heater pulse, aligned to FUSE_EN high
fig, ax = plt.subplots(2, 4, figsize=(20, 9), sharex=True)
for ri, k in enumerate('HI'):
    tr = sel(k); trs = list(tr.items())
    for ti, (lab, rs) in enumerate(trs):
        e = en_edge(rs)
        if e is None: continue
        tt = [r['t'] - e for r in rs]; c = plt.cm.viridis(ti / 5)
        pch = next((i for i in range(3) if any(r[f'duty{i}'] > 0 for r in rs)), None)
        ax[ri, 0].plot(tt, [r['vbus'] for r in rs], color=c, lw=1, label=f"{lab.split('#')[1]} ({NAMES[pch] if pch is not None else 'no pulse seen'})")
        ax[ri, 0].plot(tt, [r['pg'] * 5 for r in rs], color=c, lw=.6, ls=':')
        ax[ri, 1].plot(tt, [max(r[f'duty{i}'] for i in range(3)) for r in rs], color=c, lw=1.2)
        ax[ri, 2].plot(tt, [max(np.nan_to_num(r[f'pw{i}']) for i in range(3)) for r in rs], color=c, lw=1.2, marker='.', ms=3)
        for i in range(4): ax[ri, 3].plot(tt, [r[f'T{i}'] for r in rs], color=HC[i], lw=.8, alpha=.7)
    ax[ri, 0].set_ylabel(CFG[k], fontsize=8); ax[ri, 0].legend(title='trial (heater)', fontsize=7, loc='lower right')
    ax[ri, 0].set_xlim(-0.8, 3); ax[ri, 3].set_ylim(15, 42)
for c, t_ in enumerate(['rail V (solid), PG x5 (dotted)', 'heater duty % (pulsed heater)', 'heater power W (INA740 of the three connected)', 'thermistors C']): ax[0, c].set_title(t_)
for c in range(4): ax[-1, c].set_xlabel('s from FUSE_EN high')
plt.tight_layout(); plt.savefig(f'{OUT}/fuse_test_reset_plus_pulse.png', dpi=100); plt.close()

# 4. G: single pulses per channel, aligned to pulse start
fig, ax = plt.subplots(3, 3, figsize=(17, 11), sharex=True)
for ri, ch in enumerate(range(3)):
    for ti in range(1, 6):
        rs = by.get(f'G_pulse_ch{ch}#{ti}')
        if not rs: continue
        ts = next((r['t'] for r in rs if r[f'duty{ch}'] > 0), rs[0]['t'])
        tt = [r['t'] - ts for r in rs]; c = plt.cm.viridis((ti - 1) / 4)
        ax[ri, 0].step(tt, [r[f'duty{ch}'] for r in rs], color=c, where='post', label=f'#{ti}')
        ax[ri, 1].plot(tt, [r[f'pw{ch}'] for r in rs], color=c, marker='.', ms=3, lw=1)
        for i in range(4): ax[ri, 2].plot(tt, [r[f'T{i}'] for r in rs], color=HC[i], lw=.8, alpha=.6)
    ax[ri, 0].set_ylabel(f'pulse on {NAMES[ch]}'); ax[ri, 0].legend(fontsize=7); ax[ri, 0].set_xlim(-0.6, 4)
for c, t_ in enumerate(['heater duty %', 'heater power W (INA740)', 'thermistors C (red reg, blue nozzle, green tank, gray tank-2)']): ax[0, c].set_title(t_)
for c in range(3): ax[-1, c].set_xlabel('s from first sample with duty > 0')
plt.tight_layout(); plt.savefig(f'{OUT}/fuse_test_single_pulses.png', dpi=100); plt.close()
print('plots for', tag)
