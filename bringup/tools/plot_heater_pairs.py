"""Projected current vs voltage: left = per-channel current (5 stacked plots), right = projected peak total (existing heaters + DC1110 scenarios)."""
import json, glob, os
import numpy as np
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
S = sorted(glob.glob('logs/heater100_*_summary.json'), key=os.path.getmtime)[-1]
res = json.load(open(S)); base = {k: v['R'] for k, v in res.items()}
R1 = 48 ** 2 / 150                      # one DC1110: 15.36 ohm
Rpar, Rser2, Rser4 = R1 / 2, 2 * R1, 4 * R1
v = np.linspace(0, 55, 111)
tot0 = sum(v / r for r in base.values())
chan = [('reg heater (measured)', base['reg'], 'tab:red'), ('nozzle heater (measured)', base['nozzle'], 'tab:blue'), ('air tank heater (measured)', base['air tank'], 'tab:green'),
        ('DC1110 set: 2 in parallel (one channel, 2 such sets)', Rpar, 'purple'), ('DC1110 group: 2 in series (one channel, 2 such groups)', Rser2, 'tab:orange')]
fig = plt.figure(figsize=(20, 17))
outer = fig.add_gridspec(2, 1, height_ratios=[2.5, 1], left=0.06, right=0.985, top=0.93, bottom=0.055, hspace=0.12)
gs = outer[0].subgridspec(5, 2, width_ratios=[1, 1.15], hspace=0.12, wspace=0.18)
axs = []
for i, (lab, r, c) in enumerate(chan):
    a = fig.add_subplot(gs[i, 0], sharex=axs[0] if axs else None); axs.append(a)
    a.plot(v, v / r, color=c, lw=3); a.grid(alpha=.3); a.set_ylim(0, 8); a.set_yticks([0, 2, 4, 6, 8])
    for x_ in (48, 50): a.axvline(x_, color='gray', ls=':')
    a.text(0.02, 0.8, f'{lab}   R = {r:.2f} ohm', transform=a.transAxes, fontsize=11, fontweight='bold', va='top')
    a.text(0.62, 0.95, f'at 50 V: {50 / r:.2f} A, {50 * 50 / r:.0f} W', transform=a.transAxes, fontsize=11, va='top',
           bbox=dict(boxstyle='round', fc='white', ec='gray', alpha=.9))
    a.set_ylabel('A')
    if i < 4: plt.setp(a.get_xticklabels(), visible=False)
axs[-1].set_xlabel('supply voltage at the heater (V)'); axs[-1].set_xlim(0, 55)
axs[0].set_title('Current per channel at 100 % duty (one load or one set per plot, same 0-8 A scale)', fontsize=12)
ar = fig.add_subplot(gs[:, 1])
ar.plot(v, tot0, 'k', lw=3, label='existing 3 heaters only (reg + nozzle + air tank)')
ar.plot(v, tot0 + v / Rpar, color='tab:green', lw=3, label='+ 2 sets of 2 DC1110 in parallel, INTERLEAVED (only one set on at a time, each <= 50 % duty)')
ar.plot(v, tot0 + v / (R1 / 4), color='tab:red', lw=3, label='+ all 4 DC1110 in parallel on 1 channel (3.84 ohm)')
ar.plot(v, tot0 + 2 * v / Rpar, color='tab:purple', lw=3, ls=':', label='+ 2 sets of 2 in parallel, BOTH always on (2 channels, no interleaving; same total as all 4 parallel)')
ar.plot(v, tot0 + v / Rser4, color='tab:gray', lw=3, ls='-.', label='+ 4 DC1110 all in series')
ar.plot(v, tot0 + v / (Rser2 / 2), color='tab:orange', lw=3, ls='--', label='+ 2 groups of 2 DC1110 in series (groups in parallel)')
for x_ in (48, 50): ar.axvline(x_, color='gray', ls=':')
for y, c in ((tot0 + v / (R1 / 4), 'tab:red'), (tot0 + v / Rpar, 'tab:green'), (tot0 + v / Rser4, 'tab:gray'), (tot0 + v / (Rser2 / 2), 'tab:orange'), (tot0, 'k')):
    ar.annotate(f'{y[100]:.1f} A', (50, y[100]), xytext=(51, y[100]), color=c, fontsize=11, fontweight='bold', va='center')
ar.set_xlim(0, 58); ar.set_ylim(0, 25); ar.grid(alpha=.3)
ar.set_xlabel('supply voltage at the heaters (V)'); ar.set_ylabel('total current (A)'); ar.legend(loc='upper left', fontsize=10)
ar.set_title('PROJECTED peak total current, all loads on at 100 % (never run on the board)', fontsize=12)
ap = fig.add_subplot(outer[1])
CFG = [('4 DC1110 all in parallel, 1 channel (3.84 ohm); same as 2 sets of 2 in parallel both always on, 2 channels', R1 / 4, 'tab:red', '-'),
       ('2 sets of 2 in parallel, 2 channels INTERLEAVED (each <= 50 % duty): max average combined power', Rpar, 'tab:green', '-'),
       ('2 groups of 2 in series, 2 channels, both on (30.72 ohm per group)', R1, 'tab:orange', '--'),
       ('4 DC1110 all in series, 1 channel (61.44 ohm)', Rser4, 'tab:gray', '-.')]
for lab, r, c, ls in CFG:
    ap.plot(v, v * v / r, color=c, lw=3, ls=ls, label=f'{lab}: {50 * 50 / r:.0f} W at 50 V, {48 * 48 / r:.0f} W at 48 V')
    ap.annotate(f'{50 * 50 / r:.0f} W', (50, 2500 / r), xytext=(50.6, 2500 / r + 14), color=c, fontsize=11, fontweight='bold', va='bottom')
ap.axhline(600, color='k', lw=1.5, ls=':'); ap.text(33, 612, 'assembly rating: 4 x 150 W = 600 W at 48 V', fontsize=10)
for x_ in (48, 50): ap.axvline(x_, color='gray', ls=':')
ap.set_xlim(0, 58); ap.set_ylim(0, 700); ap.grid(alpha=.3); ap.legend(loc='upper left', fontsize=10, bbox_to_anchor=(0.0, 0.93))
ap.set_xlabel('supply voltage at the heaters (V)'); ap.set_ylabel('heat into the 4 x DC1110 assembly (W)')
ap.set_title('Total heat power into the full DC1110 assembly (all 4 heaters, one copper body) at 100 % duty, per wiring configuration (P = V^2 / R_equivalent)', fontsize=12)
fig.suptitle('Existing heater resistances measured at 100 % duty (about 50 V). DC1110 = 150 W at 48 V nameplate = 15.36 ohm each, constant-resistance assumption.\n'
             'Interleaved = the two parallel sets switch out of phase so they never conduct together; valid up to 50 % duty each. Existing heaters assumed 100 % on (worst case). Vertical dotted lines: 48 V and 50 V.', fontsize=11)
fig.savefig('analysis/plots/heater100_projection_parallel_pairs.png', dpi=90)
for V in (48, 50):
    i = int(np.argmin(abs(v - V)))
    print(V, 'V totals: existing', round(float(tot0[i]), 2), 'interleaved', round(float(tot0[i] + V / Rpar), 2), 'all series', round(float(tot0[i] + V / Rser4), 2), 'grouped series', round(float(tot0[i] + 2 * V / Rser2), 2))
