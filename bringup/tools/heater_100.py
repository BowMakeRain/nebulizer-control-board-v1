#!/usr/bin/env python3
"""2 s pulse at 100 % duty on each connected heater, one at a time; records each heater's own INA740 V / I / P.
Bench validation tool (drives the board through tools/bridge.py on :8000). Aborts (OFF) if any thermistor > 40 C."""
import json, time, urllib.request, csv, datetime, sys

URL = "http://localhost:8000"; T_ABORT = 40.0; PULSE_S = 2.0
CH = [(0, "reg", "INA740 REG heater"), (1, "nozzle", "INA740 NOZZLE heater"), (2, "air tank", "INA740 EXTRA heater 1")]

def cmd(c):
    urllib.request.urlopen(urllib.request.Request(URL + "/cmd", data=c.encode(), headers={"X-Requested-With": "dashboard"}, method="POST"), timeout=2).read()

def snap():
    d = json.load(urllib.request.urlopen(URL + "/latest", timeout=2))
    return d["data"], d["age_s"]

stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
f = open(f"logs/heater100_{stamp}.csv", "w", newline=""); w = csv.writer(f)
w.writerow(["t", "ch", "name", "phase", "vbus_v", "current_ma", "power_w", "die_c", "duty_pct", "temp_c", "age_s", "fuse_pg"])
t0 = time.time(); lastping = [0.0]

def ping():
    if time.time() - lastping[0] > 0.4: cmd("PING"); lastping[0] = time.time()

def sample(ch, name, dev, phase):
    d, age = snap()
    x = next(x for x in d["devs"] if x["name"] == dev); v = dict(x["vals"])
    T = [h["T_c"] for h in d["htr"][:4]]
    for t in T:
        if t is not None and t > T_ABORT: abort(f"thermistor {t} C")
    w.writerow([round(time.time() - t0, 3), ch, name, phase, v.get("Bus voltage (V)"), v.get("Current (mA)"), v.get("Power (W)"), v.get("Die temp (C)"),
                d["htr"][ch]["duty_pct"], d["htr"][ch]["T_c"], round(age, 3), dict(d["gpio"]).get("FUSE_PG")])
    f.flush()

def abort(msg):
    for _ in range(3): cmd("OFF")
    print("ABORT", msg, flush=True); finish(1)

def finish(code=0):
    try:
        for ch, _, _ in CH: cmd(f"X,{ch},30,100")      # restore the 30 % limit
        cmd("OFF"); cmd("RATE,250")
    except Exception: pass
    f.close(); print("done", stamp, flush=True); sys.exit(code)

def run(sec, ch, name, dev, phase):
    end = time.time() + sec
    while time.time() < end:
        sample(ch, name, dev, phase); ping(); time.sleep(0.02)

try:
    cmd("OFF"); cmd("CA"); time.sleep(0.5)
    for ch, name, dev in CH:
        cmd(f"X,{ch},100,100"); time.sleep(0.4)
        d, _ = snap(); assert d["htr"][ch]["maxduty_pct"] == 100, f"limit not applied on {name}"
        run(1.0, ch, name, dev, "before")
        cmd(f"D,{ch},100"); cmd(f"M,{ch},1"); ton = time.time()
        print(f"{name}: pulse on", flush=True)
        while time.time() - ton < PULSE_S:
            sample(ch, name, dev, "on"); ping(); time.sleep(0.02)
        cmd(f"M,{ch},0"); cmd(f"D,{ch},0"); cmd(f"X,{ch},30,100"); print(f"{name}: pulse off, {time.time() - ton:.2f} s", flush=True)
        run(3.0, ch, name, dev, "after")
        time.sleep(4)
    finish(0)
except SystemExit: raise
except Exception as e:
    print("ERROR", repr(e), flush=True)
    for _ in range(3):
        try: cmd("OFF")
        except Exception: pass
    finish(2)
