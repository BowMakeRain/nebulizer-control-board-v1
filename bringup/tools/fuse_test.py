#!/usr/bin/env python3
"""E-fuse reset / heater pulse test sequence (bench validation tool, drives the board through tools/bridge.py on :8000).

Safety: heaters only get single pulses (nominal PULSE_S, one channel at a time, duty DUTY %), only channels with a valid thermistor.
Any thermistor above T_ABORT -> OFF and exit.  Output: logs/fuse_test_<stamp>.csv (20 Hz samples + event labels) and .json (per-trial results).
"""
import json, time, sys, urllib.request, csv, os, datetime, argparse

ap = argparse.ArgumentParser()
ap.add_argument("--phases", default="all")
ap.add_argument("--n", type=int, default=5)
a = ap.parse_args()

URL = "http://localhost:8000"
T_ABORT = 40.0
PULSE_S = 0.30        # nominal; measured on-time is reported (must stay <= 0.5 s)
DUTY = 30
OBS_S = 5.0           # observation after FUSE,0
CUT_S = 0.5
CHS = [0, 1, 2]       # connected heaters only: reg, nozzle, air tank (extra1)

def cmd(c):
    req = urllib.request.Request(URL + "/cmd", data=c.encode(), headers={"X-Requested-With": "dashboard"}, method="POST")
    urllib.request.urlopen(req, timeout=2).read()

def snap():
    d = json.load(urllib.request.urlopen(URL + "/latest", timeout=2))
    return d["data"], d["age_s"]

stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
os.makedirs("logs", exist_ok=True)
fcsv = open(f"logs/fuse_test_{stamp}.csv", "w", newline="")
w = csv.writer(fcsv)
w.writerow(["t", "label", "pg", "flt", "en", "imon_v", "ftemp_v", "vbus", "T0", "T1", "T2", "T3", "T4", "T5", "duty0", "duty1", "duty2", "duty3", "pw0", "pw1", "pw2", "pw3", "motor_hz", "nfault", "sol", "age"])
t0 = time.time(); label = ["start"]; last = {}

def val(d, name, key):
    for x in d["devs"]:
        if x["name"] == name:
            for k, v in x["vals"]:
                if k.startswith(key): return v
    return None

def sample():
    d, age = snap()
    g = dict((k, v) for k, v in d["gpio"])
    adc = next((x for x in d["devs"] if x["name"].startswith("ADS7828")), None)
    imon = ft = None
    if adc:
        for k, v in adc["vals"]:
            if "IMON" in k: imon = v
            if "FUSE_TEMP" in k: ft = v
    h = d["htr"]; T = [x["T_c"] for x in h]
    names = ["INA740 REG heater", "INA740 NOZZLE heater", "INA740 EXTRA heater 1", "INA740 EXTRA heater 2"]
    pw = [val(d, n, "Power") for n in names]
    vb = val(d, "INA740 REG heater", "Bus voltage")
    row = [round(time.time() - t0, 3), label[0], g.get("FUSE_PG"), g.get("FUSE_FLT"), g.get("FUSE_EN"), imon, ft, vb] + T + \
          [x["duty_pct"] for x in h[:4]] + pw + [d["mot"]["real_hz"], d["mot"]["nfault"], d["sol"], round(age, 2)]
    w.writerow(row); fcsv.flush()
    s = dict(t=row[0], pg=row[2], flt=row[3], T=T, duty=[x["duty_pct"] for x in h], trip=[x["trip"] for x in h], mode=[x["mode"] for x in h], pw=pw, vbus=vb, imon=imon)
    last.update(s)
    for t in T:
        if t is not None and t > T_ABORT:
            emergency(f"thermistor {t} C > {T_ABORT}")
    return s

def emergency(msg):
    for _ in range(3):
        try: cmd("OFF")
        except Exception: pass
    print("ABORT:", msg, flush=True)
    results.append({"abort": msg}); finish(1)

_lp = [0.0]
def ping():
    if time.time() - _lp[0] > 0.5:
        cmd("PING"); _lp[0] = time.time()

def run_for(sec, hz=20):
    end = time.time() + sec; out = []
    while time.time() < end:
        out.append(sample()); ping(); time.sleep(1 / hz)
    return out

def settle_fuse(timeout=45):
    end = time.time() + timeout
    while time.time() < end:
        s = sample()
        if s["pg"] == 1 and s["flt"] == 1: return True
        time.sleep(0.2)
    return False

def pulse(ch):
    """single heater pulse; returns samples + measured on-window"""
    cmd(f"D,{ch},{DUTY}"); cmd(f"M,{ch},1"); ton = time.time()
    out = []
    while time.time() - ton < PULSE_S:
        out.append(sample()); time.sleep(0.04)
    cmd(f"M,{ch},0"); cmd(f"D,{ch},0")
    return out, ton

def heater_window(samples, ch):
    on = [s["t"] for s in samples if (s["duty"][ch] or 0) > 0]
    return (max(on) - min(on)) if on else 0.0

results = []

def finish(code=0):
    try:
        for c in ("OFF", "SOL,0", "MS,0", "ME,0", "MP,0"): cmd(c)
    except Exception: pass
    json.dump(results, open(f"logs/fuse_test_{stamp}.json", "w"), indent=1)
    fcsv.close(); print("done", stamp, flush=True); sys.exit(code)

def set_cfg(motor, sol, spin):
    cmd("MP,1" if motor or spin else "MP,0"); cmd("ME,1" if motor or spin else "ME,0")
    cmd("MS,667" if spin else "MS,0"); cmd(f"SOL,{1 if sol else 0}")
    time.sleep(0.8 if spin else 0.4)

def fuse_trial(name, i, motor, sol, spin, pulse_ch=None, cut=CUT_S):
    label[0] = f"{name}#{i}"
    if not settle_fuse(): print("fuse not good before trial", name, i, flush=True)
    run_for(0.6)
    pre = dict(last)
    cmd("FUSE,1"); tc = time.time()
    run_for(cut)
    cmd("FUSE,0"); ton = time.time()
    samples = []; pulsed = None
    if pulse_ch is not None:
        samples += run_for(0.05)
        ps, tp = pulse(pulse_ch); samples += ps; pulsed = (heater_window(ps, pulse_ch))
    samples += run_for(max(0.1, OBS_S - (time.time() - ton)))
    after = [s for s in samples if s["t"] >= ton - t0]
    pg_hi = next((s["t"] - (ton - t0) for s in after if s["pg"] == 1), None)
    flt_low = any(s["flt"] == 0 for s in after)
    # dropout: PG falls again after having been high
    seen = False; drop = False
    for s in after:
        if s["pg"] == 1: seen = True
        elif seen and s["pg"] == 0: drop = True
    final_ok = after[-1]["pg"] == 1 and after[-1]["flt"] == 1
    r = dict(cfg=name, trial=i, motor=motor, sol=sol, spin=spin, pulse_ch=pulse_ch, pulse_ms=None if pulsed is None else round(pulsed * 1000),
             t_pg_s=None if pg_hi is None else round(pg_hi, 3), flt_low=flt_low, pg_dropout=drop, final_ok=final_ok,
             vmin=min([s["vbus"] for s in after if s["vbus"]] or [None]), imon_max=max([s["imon"] for s in after if s["imon"] is not None] or [None]))
    r["result"] = "PASS" if (final_ok and not flt_low and not drop and pg_hi is not None and pg_hi < 3) else "FAULT"
    results.append(r); print(r, flush=True)

def phase(p): return a.phases == "all" or p in a.phases.split(",")

try:
    s = sample(); print("start", s, flush=True)
    if s["pg"] != 1: print("fuse not good at start", flush=True)
    cmd("OFF"); cmd("CA"); time.sleep(0.5)

    cfgs = [("A_idle", False, False, False), ("B_motor_en", True, False, False), ("C_sol_on", False, True, False),
            ("D_motor_en_sol", True, True, False), ("E_motor_spin", False, False, True), ("F_motor_spin_sol", False, True, True)]
    for name, m, so, sp in cfgs:
        if phase(name[0]):
            set_cfg(m, so, sp)
            for i in range(1, a.n + 1): fuse_trial(name, i, m, so, sp)
            set_cfg(False, False, False)

    if phase("G"):   # single heater pulses, no fuse action
        for ch in CHS:
            for i in range(1, a.n + 1):
                label[0] = f"G_pulse_ch{ch}#{i}"; settle_fuse(); run_for(0.5)
                ps, _ = pulse(ch); ps += run_for(2.0)
                ok = ps[-1]["pg"] == 1 and ps[-1]["flt"] == 1
                r = dict(cfg="G_pulse", ch=ch, trial=i, pulse_ms=round(heater_window(ps, ch) * 1000),
                         vmin=min([s["vbus"] for s in ps if s["vbus"]]), imon_max=max([s["imon"] for s in ps if s["imon"] is not None]),
                         pw_max=max([s["pw"][CHS.index(ch)] or 0 for s in ps]), Tmax=max(s["T"][ch] for s in ps if s["T"][ch] is not None),
                         trips=ps[-1]["trip"], pg_ok=ok, result="PASS" if ok else "FAULT")
                results.append(r); print(r, flush=True)
                run_for(3)   # let it cool

    if phase("H"):   # reset with a heater pulse right after EN goes high (soft-start window)
        for name, m in (("H_reset_pulse", False), ("I_reset_pulse_motor_en", True)):
            if phase("H") or phase("I"):
                set_cfg(m, False, False)
                for i in range(1, a.n + 1): fuse_trial(name, i, m, False, False, pulse_ch=CHS[(i - 1) % len(CHS)])
                set_cfg(False, False, False)
    finish(0)
except SystemExit:
    raise
except Exception as e:
    print("ERROR", repr(e), flush=True)
    results.append({"error": repr(e)}); finish(2)
