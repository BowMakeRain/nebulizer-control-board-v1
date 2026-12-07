"""Plots + analysis for tools/heater_100.py: raw V/I/P per pulse, steady state, resistance, projected peak current."""
import csv, glob, sys, os, json
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
S = sys.argv[1] if len(sys.argv) > 1 else sorted(glob.glob('logs/heater100_*.csv'), key=os.path.getmtime)[-1]
f = lambda x: float(x) if x not in ('', 'None', None) else float('nan')
rows = list(csv.DictReader(open(S)))
NM = ['reg', 'nozzle', 'air tank']; COL = ['tab:red', 'tab:blue', 'tab:green']
res = {}
fig1, ax = plt.subplots(3, 3, figsize=(18, 12))
for i, n in enumerate(NM):
    r = [x for x in rows if x['name'] == n]
    t = np.array([f(x['t']) for x in r]); V = np.array([f(x['vbus_v']) for x in r]); I = np.array([f(x['current_ma']) for x in r]) / 1000
    P = V * I; duty = np.array([f(x['duty_pct']) for x in r]); ph = np.array([x['phase'] for x in r])
    on_idx = np.where(duty >= 99)[0]; ts = t[on_idx[0]]; te = t[np.where(I > 0.3)[0][-1]]
    tt = t - ts
    # steady state: after current has risen (I > 50 % of final) and the first 0.5 s of the on-window excluded; until duty drops
    Ion = I[(duty >= 99) & (I > 0.3)]; Ith = 0.9 * np.median(Ion)
    sel = (t - ts >= 0.5) & (I > Ith) & (t - ts < 2.3)   # heater actually conducting (current-based window)
    # drop repeated values: keep only samples where the INA740 value changed
    keep = np.r_[True, (V[1:] != V[:-1]) | (I[1:] != I[:-1])] & sel
    Vm, Im, Pm = V[keep].mean(), I[keep].mean(), P[keep].mean()
    R = Vm / Im
    res[n] = dict(V=Vm, I=Im, P=Pm, R=R, Rstd=float(np.std(V[keep] / I[keep])), n=int(keep.sum()), I_sd=float(I[keep].std()), t_on=float(te - ts),
                  T_start=f(r[0]['temp_c']), T_max=max(f(x['temp_c']) for x in r))
    for j, (y, lab) in enumerate([(V, 'bus voltage at heater (V)'), (I, 'current (A)'), (P, 'power V x I (W)')]):
        a = ax[i, j]; a.plot(tt, y, color=COL[i], marker='.', ms=4, lw=1.2)
        a.axvspan(0.5, te - ts, color='gray', alpha=.15, label='steady-state window'); a.set_xlim(-1, 5.0)
        a.set_ylabel(f'{n}\n{lab}'); a.grid(alpha=.3)
    ax[i, 0].axhline(Vm, color='k', ls=':', lw=.8); ax[i, 1].axhline(Im, color='k', ls=':', lw=.8); ax[i, 2].axhline(Pm, color='k', ls=':', lw=.8)
    ax[i, 2].text(0.98, 0.5, f'steady state: {Pm:.1f} W\nV = {Vm:.2f} V, I = {Im:.3f} A\nR = V/I = {R:.2f} ohm', transform=ax[i, 2].transAxes, ha='right', va='center', fontsize=11,
                  bbox=dict(boxstyle='round', fc='white', ec='gray'))
for j in range(3): ax[-1, j].set_xlabel('seconds from heater-on command (2 s pulse at 100 % duty)')
ax[0, 0].legend(loc='lower left')
fig1.suptitle('100 % duty, 2 s pulse per heater, one at a time. Variable: which heater. Constant: 100 % duty, ~50 V source, 2 s on, same board. Raw V and I from each heater\'s own INA740.\n'
              'Steady state = mean over the on-window after the first 0.5 s, unique INA740 updates only (telemetry 10 Hz).', fontsize=12)
fig1.tight_layout(rect=[0, 0, 1, 0.94])

# projection
R_DC = 48 ** 2 / 150
SC = {'4 x DC1110 all in parallel': R_DC / 4, '4 x DC1110 all in series': R_DC * 4, '2 groups of 2 in series (30.72 ohm per group, groups in parallel)': R_DC}
base = {n: res[n]['R'] for n in NM}
v = np.linspace(0, 55, 111)
fig2, ax2 = plt.subplots(1, 2, figsize=(18, 8))
for n, c in zip(NM, COL): ax2[0].plot(v, v / base[n], color=c, lw=2, label=f'{n} (measured R = {base[n]:.1f} ohm)')
ax2[0].plot(v, v / R_DC, color='k', lw=2, ls='--', label=f'one DC1110 (nameplate 15.36 ohm)')
for (k, r_), ls in zip(SC.items(), [':', '-.', (0, (5, 1))]):
    ax2[0].plot(v, v / r_, color='purple', lw=1.8, ls=ls, label=f'{k}: {r_:.2f} ohm (one load)')
ax2[0].set_title('Current per load (or per channel) vs voltage at 100 % duty')
tot0 = sum(v / r for r in base.values())
for k, r_ in SC.items():
    pass
ax2[1].plot(v, tot0, color='k', lw=2.5, label=f'existing 3 heaters only')
cols = ['tab:red', 'tab:orange', 'tab:purple']
for (k, r_), c in zip(SC.items(), cols):
    n_par = 1   # r_ is the equivalent resistance of the whole scenario
    tot = tot0 + v / r_
    ax2[1].plot(v, tot, color=c, lw=2.5, label=f'existing + {k}')
    print(k, 'R group', round(r_, 3), 'at 48V', round(float((48 / r_) * n_par + 48 * sum(1 / x for x in base.values())), 2), 'A total; at 50V', round(float(50 / r_ * n_par + 50 * sum(1 / x for x in base.values())), 2))
ax2[1].axhline(14.9, color='r', lw=2, ls='--'); ax2[1].text(1, 15.2, 'e-fuse overcurrent trip ~14.9 A (R21 3.7 k, IMON 67 mV/A)', color='r')
for x_ in (48, 50): ax2[1].axvline(x_, color='gray', ls=':')
ax2[1].set_title('PROJECTED peak total current, every heater on at 100 %\nat the same time (never run on the board)')
for a in ax2:
    a.set_xlabel('supply voltage at the heaters (V)'); a.set_ylabel('current (A)'); a.grid(alpha=.3); a.legend(fontsize=9, loc='upper left'); a.set_xlim(0, 55)
ax2[0].set_ylim(0, 16); ax2[1].set_ylim(0, 28)
fig2.suptitle('Projection from the measured resistances (3 connected heaters) and the DC1110 nameplate (150 W at 48 V = 15.36 ohm). Assumes constant resistance.\n'
              'Total current is the same however the extra heaters are split over channels 3-5.', fontsize=11)
fig2.tight_layout(rect=[0, 0, 1, 0.94])
os.makedirs('analysis/plots', exist_ok=True)
fig1.savefig('analysis/plots/heater100_pulses.png', dpi=90); fig2.savefig('analysis/plots/heater100_projection.png', dpi=90)
with PdfPages('analysis/plots/heater100_report.pdf') as pdf: pdf.savefig(fig1); pdf.savefig(fig2)
json.dump(res, open(S.replace('.csv', '_summary.json'), 'w'), indent=1)
for n, r in res.items(): print(n, {k: round(v_, 3) for k, v_ in r.items()})
