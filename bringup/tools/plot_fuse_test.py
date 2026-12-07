import csv,glob,json,sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
S=sorted(glob.glob('logs/fuse_test_*.csv'))[-1]; J=S.replace('.csv','.json')
f=lambda x:float(x) if x not in('','None',None) else float('nan')
rows=list(csv.DictReader(open(S))); res=json.load(open(J))
by={}
for r in rows: by.setdefault(r['label'],[]).append(r)
col={'A':'tab:blue','B':'tab:orange','C':'tab:green','D':'tab:red','E':'tab:purple','F':'tab:brown','H':'tab:pink','I':'tab:olive'}
fig,ax=plt.subplots(4,1,figsize=(13,16))
for lab,rs in by.items():
    k=lab[0]
    if k=='G' or k=='s': continue
    # align to first EN rising edge after EN low
    t0=None
    for a,b in zip(rs,rs[1:]):
        if a['en']=='0' and b['en']=='1': t0=f(b['t']); break
    if t0 is None: continue
    t=[f(r['t'])-t0 for r in rs]
    ax[0].plot(t,[f(r['vbus']) for r in rs],color=col.get(k,'k'),alpha=.6,lw=1)
    ax[1].plot(t,[f(r['pg'])+0.03*list(by).index(lab)/10 for r in rs],color=col.get(k,'k'),alpha=.5,lw=1)
for a in ax[:2]: a.set_xlim(-0.7,5); a.axvline(0,color='k',lw=.6)
ax[0].set_ylabel('Rail V (U9 Vbus)'); ax[0].set_title('40 e-fuse resets aligned to FUSE_EN high (t=0), 0.5 s cut each. A idle | B motor en | C sol | D motor+sol | E,F motor cmd (no motor fitted) | H,I heater pulse after reset',fontsize=9)
ax[1].set_ylabel('FUSE_PG (offset per trial)')
# time to PG per trial
names=[];tp=[];cs=[]
for r in res:
    if 't_pg_s' in r: names.append(f"{r['cfg'][0]}{r['trial']}"); tp.append(r['t_pg_s']); cs.append(col[r['cfg'][0]])
ax[2].bar(range(len(tp)),tp,color=cs); ax[2].axhline(3,color='r',ls='--',lw=1,label='fault limit 3 s'); ax[2].set_ylabel('time to PG high (s)'); ax[2].set_xlabel('trial'); ax[2].legend()
# heater pulses
for ch,c in zip((0,1,2),('tab:red','tab:blue','tab:green')):
    for lab,rs in by.items():
        if lab.startswith(f'G_pulse_ch{ch}'):
            t=[f(r['t']) for r in rs]; t=[x-t[0] for x in t]
            pw=[f(r[f'pw{ch}']) for r in rs] if ch<4 else []
            ax[3].plot(t,pw,color=c,alpha=.5,lw=1)
ax[3].plot([],[],color='tab:red',label='reg (ch0)');ax[3].plot([],[],color='tab:blue',label='nozzle (ch1)');ax[3].plot([],[],color='tab:green',label='air tank (ch2)')
ax[3].set_ylabel('heater power (W)'); ax[3].set_xlabel('s'); ax[3].set_title('Single heater pulses (G): INA740 power, 15 pulses'); ax[3].legend()
plt.tight_layout(); import os; os.makedirs('analysis/plots',exist_ok=True); plt.savefig('analysis/plots/fuse_test.png',dpi=110)
