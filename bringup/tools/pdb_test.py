#!/usr/bin/env python3
"""Headless full telemetry test: PDB running PdbCanTest firmware (USB) <-> Nebulizer board (CAN, 1 Mbit/s).
Runs INFO, BUS, TEST, DEADMAN, RATES, SOAK and writes logs/pdb_test_<stamp>.txt. Nothing energizes a heater, the motor or the solenoid.
Close bridge.py / the GUI first (only one program can hold the USB port).
usage: pdb_test.py --port /dev/cu.usbmodemXXXX [--soak-min 30]"""
import argparse, datetime, os, sys, time
import serial
ap = argparse.ArgumentParser(); ap.add_argument("--port", required=True); ap.add_argument("--soak-min", type=float, default=30)
a = ap.parse_args()
os.makedirs("logs", exist_ok=True)
stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S"); log = open(f"logs/pdb_test_{stamp}.txt", "w")
s = serial.Serial(); s.port, s.baudrate, s.timeout = a.port, 115200, 0.2; s.dtr = True; s.rts = False; s.open()

def say(t): print(t, flush=True); log.write(t + "\n"); log.flush()

def run(cmd, end, timeout):
    """send cmd, print lines until one contains `end` (or timeout); returns the lines"""
    s.reset_input_buffer(); s.write((cmd + "\n").encode()); say(f"\n>>> {cmd}"); lines = []; t0 = time.time(); buf = b""
    while time.time() - t0 < timeout:
        buf += s.read(512)
        while b"\n" in buf:
            l, buf = buf.split(b"\n", 1); l = l.decode(errors="replace").strip()
            if not l or l.startswith("{") or (l.startswith("ACK op=") and l.endswith(" ok")): continue
            say(l); lines.append(l)
            if end and end in l: return lines
    return lines

s.write(b"JSON,0\n"); time.sleep(0.5); s.write(b"ARM,0\n")
say(f"PDB <-> Nebulizer telemetry test {stamp}")
res = {}
res["info"] = run("INFO", "build=", 3)
res["bus"] = run("BUS", "busoff_recoveries", 3)
res["test"] = run("TEST", " passed,", 40)
res["deadman"] = run("DEADMAN", " passed,", 40)
res["rates"] = run("RATES", "power:", 5)
res["soak"] = run(f"SOAK,{int(a.soak_min * 60)}", "of 20 frame IDs", a.soak_min * 60 + 60)
res["bus_end"] = run("BUS", "busoff_recoveries", 3)
fails = sum(l.count("[FAIL]") for k in ("test", "deadman", "soak") for l in res[k])
soak_ok = any("SOAK PASS" in l for l in res["soak"]); tests_ok = any(" 0 failed" in l for l in res["test"]) and any(" 0 failed" in l for l in res["deadman"])
say(f"\nRESULT: self-test+deadman {'PASS' if tests_ok else 'FAIL'}, soak {'PASS' if soak_ok else 'FAIL'}, {fails} failed checks")
s.write(b"JSON,100\n"); sys.exit(0 if (tests_ok and soak_ok) else 1)
