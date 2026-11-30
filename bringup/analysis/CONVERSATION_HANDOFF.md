# Nebulizer board bring-up: conversation handoff (written 2026-11-24)

Paste or attach this file to a new chat to continue. The full raw transcript is the zip in `~/Downloads/session-export-*.zip`
(very large; this file is the working summary). Project: `/Users/jasonbowman/Documents/GitHub/nebulizer-control-board-v1`
(work lives in `bringup/`). Nothing below has been committed to git.

## 0. Unrelated start of the chat
The session began with the user's 2027 employee benefits PDF (Rainmaker, CGB broker). Advice given: PPO 0 ($0 premium, $0 deductible,
$3,000 in-network out-of-pocket max), dental and vision are $0 employee-only, voluntary life max $500k on top of 1x salary basic (cap $600k
total), open enrollment ended 11/23/2026. Everything after that is the nebulizer board work.

## 1. The setup
- Board: Nebulizer control board v1 (ESP32-S3, 6 heater channels, e-fuse TPS16851A "U1", INA740 current monitors, ADS7828 ADC "U11",
  pressure sensors U14 and U17, flow sensor J6, solenoid, stepper motor). Control GUI = `bringup/lab.html` served by `bringup/tools/bridge.py`
  over a Feather + CAN link (`--can`, port was `/dev/cu.usbmodem1101`, http://localhost:8000). Launch with
  `bringup/Open Nebulizer GUI (CAN).command`. CSV logs land in `bringup/logs/`.
- Powered from a bench supply, 46 to 48 V, 7 A limit, long lead wire to the board. Sometimes tested in a freezer (ambient down to about -20 C).
- Heater mapping: reg=U9, nozzle=U12, extra1 (AIR TANK)=U15, extra2 (tank 2nd thermistor)=U10, extra3=U13, extra4=U16.
- Pressure: U17 = P1 = "pre solenoid" (left in GUI), U14 = P0 = "post solenoid" (right). Renamed from "pre/post reg".

## 2. Code changes made (all uncommitted)
| File | Change | Status |
|---|---|---|
| `bringup/lab.html` | Fuse temperature shown in C (formula below) on the Status tab; P1/P0 swapped with labels "pre solenoid"/"post solenoid"; pressure readout font 16 px, no wrap | Edited; page script syntax-checked; not on hardware |
| `bringup/NebulizerLab/NebulizerLab.ino` | Air-tank PID and over-temp trip use the HOTTER of the Extra1 and Extra2 thermistors (falls back to the one that reads; faults only if both fail) | Compiled OK; NOT flashed (flash with `tools/can_update.sh`) |
| `bringup/tools/bridge.py` | After a board reboot (uptime going backwards) it re-sends the last GUI heater setpoint/PID/freq/limits/manual duty. Heaters stay OFF | Compiles; logic tested with a fake serial port; needs the bridge restarted to take effect |
| Plot scripts in `bringup/tools/` | `plot_logs.py`, `plot_zoom.py`, `plot_all_runs.py`, `plot_tank_events.py`, `plot_tank_compact.py` | Outputs in `bringup/analysis/plots/` |

Fuse temperature formula (TPS16851A TEMP pin, ADS7828 CH7 on U11): `T[C] = 25 + (V_mV - 678) / 2.73`, about +/-4 C.
Fuse current monitor: about 67 mV per amp (GIMON about 18.2 uA/A x RIMON 3.7 k). IMON is on ADS7828 CH6.

## 3. The duty-limit finding (latest work)
The board firmware default is `maxDuty = 30` percent per heater (`NebulizerLab.ino`, struct Heater). The max-duty limit is not reported
back over CAN, so the bridge remembers what the GUI sent (`SHADOW`) and the GUI shows that. Every board reboot silently put the board back
to 30 percent while the GUI still showed 50 or 100. This matched the log: tank duty pinned at 30 percent through the events, reboots at
20:47:39 and 21:21:43, and tank duty reaching 88 percent only after the user re-sent the limit at about 21:19:30. Fix = the `bridge.py` re-send
above. Not done: a firmware default of 100 percent (rejected as a safety trade-off: three heaters at 100 percent can exceed the 7 A supply limit).

## 4. Data and analysis findings
Logs from 2026-11-23 (host local time): 20:17, 20:32, 20:43, 21:01, 21:27 (five runs, 45,003 rows). A 15-row file from Nov 16 was skipped.
- E-fuse power cuts at 20:25:19 (run 1), 20:47:39 (run 3) and 21:35:58 (run 5). Runs 2 and 4 had none.
- Runs 1 and 3: the board uptime counter reset at the instant of the cut (ESP32 rebooted), the load was under 1 A, FLT and PG both went low
  and stayed low (latched-looking), rail stuck at about 1.5 V.
- Run 5: no reboot; PG dropped first with FLT still high, the rail collapsed within one sample; FLT went low about 74 s later; afterwards the
  rail pulsed to 3 to 4 V (restart attempts). Current before the cut was about 4 A.
- A reboot at 21:21:43 in run 4 did NOT cut power. Board temperature at the cuts: 21 to 31 C (runs 1 and 3), 10 to 13 C (run 5).
- Overcurrent ruled out (trip about 14.8 A, 3 ms timer; measured peaks about 4 to 5.6 A). Earlier theory that it was an overcurrent trip was WITHDRAWN.
- Fuse die temperature about 18 to 20 C: not overheating. Single-sample dips to about -27 C in the plots are ADC glitches.
- Flow sensor: reported (about 0) in runs 1 to 3; not responding in runs 4 and 5. Post-solenoid pressure above 20 psi only in runs 4 and 5
  (7 events: 21:15:17 30 s, 21:16:09 67 s, 21:18:03 22 s, 21:19:03 4 s, 21:31:21 35 s, 21:32:54 6 s, 21:34:26 10 s).
- Tank heater: duty pinned at 30 percent during events; mean power 30 to 36 W; tank thermistor dipped 1.7 to 2.6 C on flows of 22 s or more.
  Estimates (about +/-30 percent): thermal mass about 0.7 kJ/K; self-cooling with heater off about -6.7 C/min (tau about 83 s); hold power
  about 3 W (28 C room), 10 W (21 C), 30 W (18.6 C); gas flow costs about 25 to 35 W extra; heater at 100 percent duty is about 97 W at 46 V.
- Heater trips (code 2, thermistor sensor fault) in run 4: nozzle 21:16:04, 21:17:38; tank 21:19:28, 21:20:43; also two nozzle trips earlier.
- User-reported freezer failure: runs fine at 0.7 to 2 A, heater-channel voltage drops to 0, power-cycling the bench supply gives 0 A at
  48 V and the heater rail shows about 3 V for a few seconds then decays; happens mainly in the freezer, not on the bench; board sealed, no shorts.

## 5. E-fuse (TPS16851A) setup, confirmed against the user's schematic and the datasheet
R10 100k / R12 3.6k on EN/UVLO (turn-on about 34.5 V, off about 32 V); R11 100k / R17 2.2k on OVP (about 54 V rising, 52 V falling, my calculation);
R18 40.2k (IREF), R21 3.7k (IMON), R19 1.35k (ILIM), R20 402k (SFT_SEL); C19 3.3 nF (ITIMER 3 ms), C20 47 nF (dV/dt: soft start 47 ms,
0.2 A inrush); R1 150 ohm and C1 1 uF on VDD; R6/R9 10k pull-ups to 3V3 on PG and FLT. SWEN (pin 20) and MODE (pin 12) are left open.
EN/UVLO shares a net with ESP32 GPIO43 (FUSE_EN; GPIO43 is also UART0 TX at reset). Firmware drives FUSE_EN high at boot; GUI "Power" button = CUT then ON.
Datasheet facts used: faults that latch (FLT low) include short-circuit fast trip, over-temp, persistent overcurrent, start-up timeout, FET-health
faults, IMON/IREF/ITIMER pin faults and SWEN pulled low externally. UV and OV shutdowns do not latch and leave FLT high. Latch clears by power cycling or by
pulling EN/UVLO below about 0.42 V (datasheet section 7.3.11, PDF page 31; thresholds in section 6.5, PDF page 8).

## 6. Open questions and next steps
1. Restart the bridge so the re-send fix is live; re-check the GUI shows the true duty limit after a reboot.
2. Flash the tank-PID firmware (`bringup/tools/can_update.sh`) when ready; not tested on hardware.
3. Next time it cuts out: try GUI Power CUT then ON before cycling the supply; measure U1 pins 16 (EN), 20 (SWEN), 13 (FLT), 19 (PG), 9 (VDD);
   put a scope on +VBAT (look for dips below 32 V or spikes above 54 V at the board input) with a trigger on PG falling.
4. Long supply lead: consider a 100 to 470 uF (63 V or more) capacitor at the board input, shorter or thicker leads, supply remote sense, and
   a lower voltage (about 40 to 44 V). Lower voltage cuts heater power as V squared (tank limit about 97 W to about 73 W at 40 V).
5. Idea not built: firmware auto-retry that pulses FUSE_EN low then high if PG stays low while the enable is high.
6. Log the ESP32 reset history (CAN heartbeat 0x701 has the last 4 reset reasons and boot count) into the CSV; the `sys.rst` column only shows the last reason.
7. The flow sensor (J6) stopped reporting in runs 4 and 5; cause unknown.
8. Check temperature ratings of the other parts if the freezer is the trigger (the TPS16851A itself is rated -40 to 125 C).
9. Unresolved: no multimeter or scope measurements exist yet; all cause statements above are inferences from logs.
