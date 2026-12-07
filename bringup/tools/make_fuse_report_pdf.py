"""One tall PDF report of a tools/fuse_test.py run: header + timeline + aligned resets + reset/pulse + single pulses."""
import csv, glob, json, sys, os
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from collections import defaultdict
S = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob('logs/fuse_test_*.csv'), key=os.path.getmtime)[-1]
J = S.replace('.csv', '.json'); stamp = os.path.basename(S)[10:-4]
f = lambda x: float(x) if x not in ('', 'None', None) else float('nan')
rows = list(csv.DictReader(open(S)))
for r in rows:
    for k in r:
        if k != 'label': r[k] = f(r[k])
res = json.load(open(J))
by = {}
for r in rows: by.setdefault(r['label'], []).append(r)
T = np.array([r['t'] for r in rows]); col = lambda k: np.array([r[k] for r in rows])
NM = ['reg', 'nozzle', 'air tank', 'air-tank sensor 2']; HC = ['tab:red', 'tab:blue', 'tab:green', 'gray']
def en_edge(rs):
    for a, b in zip(rs, rs[1:]):
        if a['en'] == 0 and b['en'] == 1: return b['t']
def sel(k): return {l: rs for l, rs in by.items() if l[0] == k and not l.startswith(('G_', 'start'))}
def tc(k): return plt.cm.viridis(k)
PHASE = {'A': 'A idle', 'B': 'B motor drv', 'C': 'C solenoid', 'D': 'D motor drv+sol', 'E': 'E motor cmd', 'F': 'F motor cmd+sol', 'G': 'G single pulses', 'H': 'H reset+pulse', 'I': 'I reset+pulse, motor drv'}

W = 20
H = dict(head=6.8, tl=14, rs=24, hi=9.5, g=11.5)
fig = plt.figure(figsize=(W, sum(H.values())))
TOT = sum(H.values())
class Sec:
    def __init__(self, top_in, h_in):
        self.top = 1 - top_in / TOT; self.h = h_in / TOT; self.hin = h_in
    def A(self, y): return self.top - (1 - y) * self.h          # section-relative y -> figure y
    def text(self, x, y, s, **k): return fig.text(x, self.A(y), s, **k)
    def subplots(self, nr, nc, sharex=False, gridspec_kw=None):
        g = dict(gridspec_kw or {}); top = g.pop('top', 1); bot = g.pop('bottom', 0)
        gs = fig.add_gridspec(nr, nc, top=self.A(top), bottom=self.A(bot), **g)
        ax = np.empty((nr, nc), object)
        for i in range(nr):
            for j in range(nc):
                ax[i, j] = fig.add_subplot(gs[i, j], sharex=(ax[0, j] if sharex and i else None))
        for i in range(nr - 1 if sharex else 0):
            for j in range(nc): plt.setp(ax[i, j].get_xticklabels(), visible=False)
        return ax.reshape(nr, nc) if nc > 1 else ax[:, 0] if nr > 1 else ax[0]
    def add_axes(self, r): return fig.add_axes([r[0], self.A(r[1] + r[3]) if False else self.A(r[1]) , r[2], r[3] * self.h])
cum = np.cumsum([0] + list(H.values()))
sf = [Sec(cum[i], list(H.values())[i]) for i in range(5)]
HGT = {id(s_): s_.hin for s_ in sf}

import textwrap
def title(s, head, lines, h=None):
    lines = [w for l in lines for w in textwrap.wrap(l, 185, subsequent_indent="    ")]
    h = h or HGT[id(s)]
    s.text(0.01, 1 - 0.12 / h, head, ha='left', va='top', fontsize=17, fontweight='bold')
    s.text(0.01, 1 - 0.62 / h, "\n".join(lines), ha='left', va='top', fontsize=11.5, linespacing=1.5)

# ---------------- header
s = sf[0]
g = defaultdict(list)
for r in res: g[r.get('cfg', '?')].append(r)
lines = ["Nebulizer PCB V1: e-fuse (TPS16851A) reset and heater-pulse test. Goal: try to reproduce the e-fuse latching off.",
         f"Run {stamp}. 55 trials, 343 s, 0 faults. Board on 46 V VBAT, CAN 50 kbit/s via Feather bridge. Heaters connected: reg, nozzle, air tank. No motor fitted. Thermistors stayed 21.5-22.6 C (abort limit 40 C).",
         "Constant in every trial: 'reset' = FUSE_EN cut for 0.5 s then driven high, observed 5 s. Heater pulse = 30 % duty, ~0.3 s commanded, one heater at a time (measured on-window up to ~0.5 s). PASS = power-good back < 3 s, no FLT, no dropout."]
title(s, "E-fuse reset / heater pulse test: summary", lines)
hdr = ["Config (what is different)", "Trials", "Pass", "Time to PG (s)"]
desc = {'A_idle': 'A  idle: motor driver off, solenoid off', 'B_motor_en': 'B  motor driver enabled (no STEP)', 'C_sol_on': 'C  solenoid on',
        'D_motor_en_sol': 'D  motor driver enabled + solenoid on', 'E_motor_spin': 'E  motor driver on + 200 rpm STEP (no motor fitted)',
        'F_motor_spin_sol': 'F  as E + solenoid on', 'G_pulse': 'G  single heater pulses, no fuse reset (reg/nozzle/tank x5)',
        'H_reset_pulse': 'H  reset + heater pulse 50 ms after EN high', 'I_reset_pulse_motor_en': 'I  as H + motor driver enabled'}
tab = []
for k, v in g.items():
    tp = [r['t_pg_s'] for r in v if r.get('t_pg_s') is not None]
    tab.append([desc.get(k, k), str(len(v)), f"{[r['result'] for r in v].count('PASS')}", f"{min(tp):.2f}-{max(tp):.2f}" if tp else 'n/a (no reset)'])
ax = fig.add_axes([0.01, s.A(0.0), 0.98, 0.50 * s.h]); ax.axis('off')
t = ax.table(cellText=tab, colLabels=hdr, loc='upper left', cellLoc='left', colWidths=[0.55, 0.08, 0.08, 0.17])
t.auto_set_font_size(False); t.set_fontsize(11); t.scale(1, 1.55)
for (r_, c_), cell in t.get_celld().items():
    if r_ == 0: cell.set_facecolor('#dde'); cell.set_text_props(fontweight='bold')

# ---------------- 1 timeline
s = sf[1]
title(s, "1. Full time series (all 55 trials, left to right in the order run)",
      ["Variable: test configuration, shaded/labelled along the top (A-F resets, G single pulses, H-I resets with a pulse). Red bands = FUSE_PG low = the 0.5 s fuse cut of each reset.",
       "Constant: board, supply (46 V), heater pulse settings. Thermistor panel is zoomed to 21-24 C (the 40 C abort limit is far above)."])
ax = s.subplots(4, 1, sharex=True, gridspec_kw=dict(height_ratios=[2.2, 1.3, 2.2, 0.8], top=0.86, bottom=0.05, left=0.07, right=0.985, hspace=0.12))
ax[0].plot(T, col('vbus'), 'k', lw=1, label='rail voltage (INA740 U9)')
ax[0].fill_between(T, 0, 52, where=col('pg') == 0, color='red', alpha=.25, step='post', label='FUSE_PG low (0.5 s cut)')
ax[0].set_ylim(0, 62); ax[0].set_ylabel('rail V'); ax[0].legend(loc='lower left', ncol=2)
for i in range(4): ax[1].plot(T, col(f'T{i}'), color=HC[i], lw=1.2, label=NM[i])
ax[1].set_ylim(21, 24); ax[1].set_ylabel('thermistors (C)'); ax[1].legend(ncol=4, loc='upper left', fontsize=9)
for i in range(3): ax[2].plot(T, col(f'pw{i}'), color=HC[i], lw=1, marker='.', ms=3, label=f'{NM[i]} heater power')
ax[2].set_ylabel('heater power (W)'); ax[2].legend(ncol=3, loc='upper left')
on = np.zeros(len(T), bool)
for i in range(4): on |= col(f'duty{i}') > 0
ax[3].fill_between(T, 0, 1, where=on, color='orange', step='post'); ax[3].set_yticks([]); ax[3].set_ylabel('heater\ncommanded on')
ax[3].set_xlabel('seconds from start of test')
cur = None; start = T[0]; spans = []
labs = [r['label'] for r in rows]
for tt, l in zip(list(T) + [T[-1]], labs + ['z']):
    k = l[0]
    if k != cur:
        if cur: spans.append((cur, start, tt))
        cur, start = k, tt
for k, a_, b_ in spans:
    if k in PHASE:
        for x in ax: x.axvline(a_, color='k', lw=.6, ls=':')
        ax[0].text((a_ + b_) / 2, 61.5, PHASE[k], ha='center', va='top', fontsize=9, rotation=0 if (b_ - a_) > 60 else 90)

# ---------------- 2 resets A-F
s = sf[2]
title(s, "2. Fuse resets A-F, trials of the SAME configuration overlaid and time-aligned",
      ["Variable (one row each): what is enabled during the reset: A idle | B motor driver on | C solenoid on | D motor driver + solenoid | E motor driver + 200 rpm STEP (no motor fitted) | F as E + solenoid.",
       "Constant: no heater on, 0.5 s cut, 5 trials per row (colour = trial 1 to 5). t = 0 is the moment FUSE_EN goes high; the cut is -0.5 to 0 s. Dotted line = FUSE_PG (shown x5).",
       "Left: rail voltage. Middle: thermistors (red reg, blue nozzle, green air tank, gray tank sensor 2). Right: e-fuse current monitor IMON (mV; 1 mV steps are ADC resolution)."])
CFGT = {'A': 'A  idle', 'B': 'B  motor driver on', 'C': 'C  solenoid on', 'D': 'D  motor driver\n+ solenoid', 'E': 'E  motor cmd\n200 rpm', 'F': 'F  motor cmd\n+ solenoid'}
ax = s.subplots(6, 3, sharex='col', gridspec_kw=dict(top=0.88, bottom=0.035, left=0.075, right=0.985, hspace=0.22, wspace=0.18))
for ri, k in enumerate('ABCDEF'):
    for ti, (lab, rs) in enumerate(sel(k).items()):
        e = en_edge(rs)
        if e is None: continue
        tt = [r['t'] - e for r in rs]; c = tc(ti / 4)
        ax[ri, 0].plot(tt, [r['vbus'] for r in rs], color=c, lw=1.4, label=f'trial {ti + 1}')
        ax[ri, 0].plot(tt, [r['pg'] * 5 for r in rs], color=c, lw=.8, ls=':')
        for i in range(4): ax[ri, 1].plot(tt, [r[f'T{i}'] for r in rs], color=HC[i], lw=1, alpha=.6)
        ax[ri, 2].plot(tt, [r['imon_v'] * 1000 for r in rs], color=c, lw=1.2)
    ax[ri, 0].set_ylabel(CFGT[k] + '\nrail V', fontsize=10); ax[ri, 0].set_xlim(-0.8, 5)
    ax[ri, 1].set_ylim(21, 24); ax[ri, 2].set_ylim(0, 6)
ax[0, 0].legend(fontsize=8, loc='lower right', ncol=5)
for c_, t_ in enumerate(['Rail voltage (V)', 'Thermistors (C)', 'E-fuse IMON (mV)']): ax[0, c_].set_title(t_, fontsize=12)
for c_ in range(3):
    ax[-1, c_].set_xlabel('seconds from FUSE_EN high')
    for r_ in range(6): ax[r_, c_].set_xlim(-0.8, 5)

# ---------------- 3 H/I
s = sf[3]
title(s, "3. Fuse reset + heater pulse right after power returns (H and I), trials overlaid and aligned",
      ["Variable: row H = motor driver off, row I = motor driver enabled; the pulsed heater rotates by trial: 1 reg, 2 nozzle, 3 air tank, 4 reg, 5 nozzle (shown in legend).",
       "Constant: pulse = 30 % duty, commanded 50 ms after FUSE_EN goes high (while the rail is still ramping), ~0.3 s, one heater at a time, solenoid off. t = 0 is FUSE_EN high. Dotted = FUSE_PG (x5)."])
ax = s.subplots(2, 4, sharex=True, gridspec_kw=dict(top=0.80, bottom=0.08, left=0.055, right=0.985, hspace=0.12, wspace=0.22))
for ri, k in enumerate('HI'):
    for ti, (lab, rs) in enumerate(sel(k).items()):
        e = en_edge(rs)
        if e is None: continue
        tt = [r['t'] - e for r in rs]; c = tc(ti / 4)
        pch = next((i for i in range(3) if any(r[f'duty{i}'] > 0 for r in rs)), None)
        ax[ri, 0].plot(tt, [r['vbus'] for r in rs], color=c, lw=1.4, label=f"trial {ti + 1}: {NM[pch] if pch is not None else '?'}")
        ax[ri, 0].plot(tt, [r['pg'] * 5 for r in rs], color=c, lw=.8, ls=':')
        ax[ri, 1].plot(tt, [max(r[f'duty{i}'] for i in range(3)) for r in rs], color=c, lw=1.6)
        ax[ri, 2].plot(tt, [max(np.nan_to_num(r[f'pw{i}']) for i in range(3)) for r in rs], color=c, lw=1.6, marker='.', ms=4)
        for i in range(4): ax[ri, 3].plot(tt, [r[f'T{i}'] for r in rs], color=HC[i], lw=1, alpha=.6)
    ax[ri, 0].set_ylabel(('H  motor driver off' if k == 'H' else 'I  motor driver on'), fontsize=10); ax[ri, 0].legend(fontsize=7.5, loc='lower right'); ax[ri, 0].set_xlim(-0.8, 3)
    ax[ri, 3].set_ylim(21, 24)
for c_, t_ in enumerate(['Rail voltage (V)', 'Heater duty (%)', 'Pulsed heater power (W, INA740)', 'Thermistors (C)']): ax[0, c_].set_title(t_, fontsize=12)
for c_ in range(4):
    ax[-1, c_].set_xlabel('seconds from FUSE_EN high')
    for r_ in range(2): ax[r_, c_].set_xlim(-0.8, 3)

# ---------------- 4 G
s = sf[4]
title(s, "4. Single heater pulses, no fuse reset (G), trials overlaid and aligned",
      ["Variable (one row each): which heater is pulsed: reg, nozzle, air tank. Colour = repeat 1 to 5.",
       "Constant: 30 % duty, ~0.3 s commanded, one heater at a time, fuse not touched, motor and solenoid off. t = 0 is the first sample where the heater duty is above 0.",
       "Power is the heater's own INA740; short pulses can fall between samples (about 17 per second), so some pulses read low or 0 W even though duty shows the heater was on."])
ax = s.subplots(3, 3, sharex=True, gridspec_kw=dict(top=0.78, bottom=0.07, left=0.065, right=0.985, hspace=0.15, wspace=0.2))
for ri in range(3):
    for ti in range(1, 6):
        rs = by.get(f'G_pulse_ch{ri}#{ti}')
        if not rs: continue
        ts = next((r['t'] for r in rs if r[f'duty{ri}'] > 0), rs[0]['t'])
        tt = [r['t'] - ts for r in rs]; c = tc((ti - 1) / 4)
        ax[ri, 0].step(tt, [r[f'duty{ri}'] for r in rs], color=c, where='post', lw=1.6, label=f'repeat {ti}')
        ax[ri, 1].plot(tt, [r[f'pw{ri}'] for r in rs], color=c, marker='.', ms=4, lw=1.4)
        for i in range(4): ax[ri, 2].plot(tt, [r[f'T{i}'] for r in rs], color=HC[i], lw=1, alpha=.6)
    ax[ri, 0].set_ylabel(f'pulse on {NM[ri]}', fontsize=11); ax[ri, 0].set_xlim(-0.6, 4)
    ax[ri, 2].set_ylim(21, 24)
ax[0, 0].legend(fontsize=8, ncol=5, loc='upper right')
for c_, t_ in enumerate(['Heater duty (%)', 'Heater power (W, INA740)', 'Thermistors (C): red reg, blue nozzle, green tank, gray tank-2']): ax[0, c_].set_title(t_, fontsize=11)
for c_ in range(3):
    ax[-1, c_].set_xlabel('seconds from pulse start')
    for r_ in range(3): ax[r_, c_].set_xlim(-0.6, 4)

out = 'analysis/plots/fuse_test_report.pdf'
fig.savefig(out); fig.savefig(os.environ.get('REPORT_PNG', '/dev/null'), dpi=60, format='png') if os.environ.get('REPORT_PNG') else None
print(out, os.path.getsize(out) // 1024, 'KB', fig.get_size_inches())
