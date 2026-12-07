# Nebulizer Control Board V1 — hardware / software requirements

This document is the hardware/software requirement source of truth for the ESP32-S3 nebulizer control board ("Nebulizer PCB V1"), as exercised by the bring-up firmware in `bringup/`.

**When software code, schematic, and this file disagree, update this file first to match the schematic, then align the code to it.**

---

## 1. Scope

This document defines the hardware / software interface requirements for:
- the nebulizer MCU and digital control pins
- communication with ICs over GPIO, ADC, I2C, and similar interfaces
- six heater channels, the stepper driver (liquid pump), the solenoid valve and the e-fuse
- the CAN interface between the board and the drone (command, telemetry, heartbeat, firmware update)

### 1.1 Measurement recording terminology
For all measurement requirements in this document, **read and record** means:

1. firmware SHALL read the required device register or ADC conversion;
2. firmware SHALL preserve the raw bit/count value read from the device;
3. firmware SHALL calculate the converted physical value required by this document;
4. CAN telemetry SHALL carry the converted physical value as fixed-point (section 9.3); downstream consumers SHALL NOT need to repeat the device conversion;
5. a value that could not be read SHALL be sent as invalid: `0x7FFF` (signed 16-bit) or `0xFFFF` (unsigned 16-bit).

**SHALL** = mandatory, **SHOULD** = recommended, **MAY** = optional. **Host** = the drone flight computer over CAN (or, on the bench, a PC through USB or the Feather CAN bridge).

### 1.2 Status of the code referenced in this document — validation code only

The source code in `bringup/` (and excerpted in Appendix A) is **bring-up / validation code**, including the PDB test firmware (`PdbCanTest/`) that acts as the CAN host during bench tests. It was written to exercise the hardware on the bench. **It is a suggestion, not a source of truth**: it is provided as a reference for how each device was read and how the CAN host side was exercised, and the schematic and the requirements in this document take precedence over it.

- It is **not** production firmware and **not** a design for the drone integration.
- Nothing in it, including the CAN protocol constants, the PID structure, the defaults and the bench tools, is a requirement for the drone integration unless it is stated as SHALL/SHOULD in sections 2–12.
- Values labelled "default" are the defaults of the validation code, not requirements.
- The drone software team SHALL write its own implementation from the requirements and the device datasheets, and MAY use the validation code to cross-check register usage, scaling and timing.

| Item | Validation source (not for direct reuse) |
|---|---|
| Board firmware | `NebulizerLab/NebulizerLab.ino` (last flashed build id `2D7205F1`, tag `fuse-keep-motor`) |
| CAN message constants | `NebCanProto.h` |
| CAN host used for PDB bench tests (reference for the host side) | `PdbCanTest/PdbCanTest.ino` (standalone test firmware for the avionics PDB; TWAI TX = GPIO40, RX = GPIO39; nothing in it is, or edits, flight firmware) |
| Bench CAN bridge | `FeatherCanBridge/FeatherCanBridge.ino`, `tools/bridge.py` |
| Bench GUIs | `lab.html`, `pdb_lab.html` (http://localhost:8000 via `tools/bridge.py`) |
| Schematic netlist | `hardware/NebulizerV1.NET` |
| Recorded test logs | `logs/*.csv`; plots in `analysis/plots/`, scripts in `tools/plot_*.py` |

### 1.3 Name key (schematic / netlist name → intended use)
The netlist and firmware use generic names for the spare heater channels. After this table the document uses the **intended name**.

| Netlist / firmware name | Power stage / monitor | Intended use (name used in this document) |
|---|---|---|
| `reg` (`REG_HEATER_TRIG`, `REG_THERM`) | `U18` / `U9` | **Regulator heater** and its thermistor |
| `nozzle` (`NOZZLE_HEATER_TRIG$`, `NOZZLE_THERM`) | `U20` / `U12` | **Nozzle heater** and its thermistor |
| `extra1` (`EXTRA_HEATER_TRIG1$`, `EXTRA_THERM1`) | `U22` / `U15` | **Tank heater**; `EXTRA_THERM1` is **tank thermistor 1** |
| `extra2` (`EXTRA_HEATER_TRIG2$`, `EXTRA_THERM2`) | `U19` / `U10` | **No heater fitted**; `EXTRA_THERM2` is **tank thermistor 2** (same tank heater as above) |
| `extra3` (`EXTRA_HEATER_TRIG3$`) | `U21` / `U13` | **Air Heater 1** |
| `EXTRA_THERM3` | – | **Air heater thermistor** (the thermistor for the air heaters, Air Heater 1 and 2) |
| `extra4` (`EXTRA_HEATER_TRIG4$`) | `U23` / `U16` | **Air Heater 2** |
| `EXTRA_THERM4` | – | Unused |
| Pressure `U14` (I2C0) / `U17` (I2C1) | – | **Pressure 0** (after the solenoid) / **Pressure 1** |

---

## 2. Configured / Software-Visible IC Inventory

Only ICs that are programmable, software-configured, or directly read by firmware are listed here.

### 2.1 Board-resident ICs
- MCU: `ESP32-S3-WROOM-1U-N16R2` (`U2`)
- CAN transceiver: `TJA1051TK/3/1J` (`U3`)
- Heater power monitors: `INA740BIREMR` — `U9`, `U12`, `U16` (I2C0), `U15`, `U10`, `U13` (I2C1)
- Thermistor / e-fuse ADC: `ADS7828EB/250` (`U11`)
- Pressure sensors: `SSCDANN150PG2A3` (`U14` I2C0, `U17` I2C1)
- Container temperature / humidity: `SHT45-AD1F-R2` (`U4`)
- Unique ID / EEPROM: `24AA02UIDT-I/OT` (`U5`)
- Liquid flow sensor: Sensirion `SLF3S` (connector `J6`)
- Stepper driver: `DRV8434APWPR` (`U6`)
- E-fuse: `TPS16851AVMAR` (`U1`)

### 2.2 Hardware with no software interface (listed for context)
- Heater gate drivers `LTC7001IMSE` (`U18`–`U23`) → heater MOSFETs `Q1`–`Q6` (`CSD19537Q3`)
- Solenoid low-side switch `Q7` (`SQ2364EES`)
- 24 V buck `LMR38020FSDDAR` (`U8`), always enabled, supplies the stepper

### 2.3 Heater channel map
Channels are numbered 0–5 in firmware and CAN. There are six heater power stages and six thermistor inputs, but **five heater loads**: the tank heater has two thermistors.

| Ch | Key | Heater load | Gate driver | Power monitor | Thermistor (ADS7828 channel) | Notes |
|---|---|---|---|---|---|---|
| 0 | `reg` | Regulator | `U18` | `U9` | `REG_THERM` (0) | |
| 1 | `nozzle` | Nozzle | `U20` | `U12` | `NOZZLE_THERM` (1) | |
| 2 | `extra1` | **Tank heater** | `U22` | `U15` | Tank thermistor 1 (2) | The tank heater has **two thermistors**: tank thermistor 1 (2) and 2 (3). It regulates on the hotter of the two (7.1.4) |
| 3 | `extra2` | **No heater load fitted** (its power stage `U19` / monitor `U10` exist but are not used for a heater) | `U19` | `U10` | Tank thermistor 2 (3) | Only the thermistor input is used: it is the tank heater's second sensor |
| 4 | `extra3` | **Air Heater 1** | `U21` | `U13` | air heater thermistor (4) | Air Heater 1 and 2 share the air heater thermistor |
| 5 | `extra4` | **Air Heater 2** | `U23` | `U16` | air heater thermistor (4) | Uses the same thermistor as Air Heater 1; which of the two is "1" or "2" is arbitrary. `EXTRA_THERM4` (5) is unused |

---

## 3. MCU Pin and Bus Requirements

### 3.1 Heater PWM outputs

| Schematic Net Name | Function | MCU GPIO | Software variable / object naming | Notes |
|---|---|---|---|---|
| `REG_HEATER_TRIG` | Heater 0 gate drive | 42 | `H[0].pin` | Active high, LEDC PWM |
| `NOZZLE_HEATER_TRIG$` | Heater 1 gate drive | 36 | `H[1].pin` | Active high, LEDC PWM |
| `EXTRA_HEATER_TRIG1$` | Heater 2 gate drive (air tank) | 37 | `H[2].pin` | Active high, LEDC PWM |
| `EXTRA_HEATER_TRIG2$` | Heater 3 gate drive | 11 | `H[3].pin` | Active high, LEDC PWM |
| `EXTRA_HEATER_TRIG3$` | Heater 4 gate drive | 47 | `H[4].pin` | Active high, LEDC PWM |
| `EXTRA_HEATER_TRIG4$` | Heater 5 gate drive | 14 | `H[5].pin` | Active high, LEDC PWM |

- Firmware SHALL drive all six heater pins LOW as the first action after reset.
- PWM resolution 10 bit; default **100 Hz**; settable 1 Hz–20 kHz per channel. The LEDC timers are shared, so after a frequency change firmware SHALL read back the real frequency of all channels.

### 3.2 Heater power-monitor ALERT inputs

| Schematic Net Name | Function | MCU GPIO | Notes |
|---|---|---|---|
| `REG_HTR_ALRT` | `U9` ALERT | 41 | Read as plain input only |
| `NOZZLE_HTR_ALRT` | `U12` ALERT | 35 | Read as plain input only |
| `EXTRA_HTR_ALRT1` | `U15` ALERT | 38 | Read as plain input only |
| `EXTRA_HTR_ALRT2` | `U10` ALERT | 10 | Read as plain input only |
| `EXTRA_HTR_ALRT3` | `U13` ALERT | 48 | Read as plain input only |
| `EXTRA_HTR_ALRT4` | `U16` ALERT | 21 | Read as plain input only |

The INA740 ALERT function is not configured yet (section 5.1.1, 14.4).

### 3.3 Stepper driver `U6` (DRV8434A)

| Schematic Net Name | Function | MCU GPIO | Software variable / object naming | Notes |
|---|---|---|---|---|
| `MOTOR_NSLEEP` | nSLEEP | 5 | `PIN_M_SLEEP` | HIGH = awake; LOW pulse ≥ 5 ms clears a driver fault |
| `MOTOR_DRIVER_EN` | ENABLE | 6 | `PIN_M_EN` | Output, or Hi-Z input (mode 2) |
| `MOTOR_DIR` | DIR | 7 | `PIN_M_DIR` | Output |
| `MOTOR_STEP` | STEP | 15 | `PIN_M_STEP` | LEDC, 50 % duty; LOW when stopped |
| `MOTOR_NFAULT` | nFAULT | 8 | `PIN_DRV_NFAULT` | Input, LOW = fault (`R33` pull-up) |
| `MOTOR_STL_MODE` | STL_MODE | 16 | `PIN_M_STLMODE` | Output LOW / HIGH, or Hi-Z input |
| `MOTOR_TRQ_CNT_ADC$` | TRQ_CNT | 17 | `PIN_M_TRQ` | Analog input, read in mV |
| `MOTOR_STL_REP` | STL_REP | 18 | `PIN_M_STLREP` | Input (`R34` pull-up); held LOW = stall reporting disabled |

Microstepping is fixed in hardware by `R29`–`R32` (`M0`/`M1`) and SHALL be **2 microsteps** (half step); VREF (current limit) by `R13`/`R14`.

### 3.4 Other control and monitor pins

| Schematic Net Name | Function | MCU GPIO | Software variable / object naming | Notes |
|---|---|---|---|---|
| `SOL_TRIG` | Solenoid valve (via `R58` to `Q7`) | 9 | `PIN_SOL` | Active high, low-side switch; LOW at boot |
| `FUSE_EN/UVLO` | E-fuse EN/UVLO | 43 | `PIN_FUSE_EN` | Driven HIGH at boot, or Hi-Z input |
| `FUSE_PG` | E-fuse power good | 44 | `PIN_FUSE_PG` | Input, HIGH = good (`R6` pull-up) |
| `FUSE_FLT` | E-fuse fault | 4 | `PIN_FUSE_FLT` | Input, LOW = latched fault (`R9` pull-up) |

GPIO43/44 are the default UART0 pins.

### 3.5 CAN transceiver TWAI/CAN interface

| Schematic Net Name | Function | MCU GPIO | Software variable / object naming | Notes |
|---|---|---|---|---|
| `CAN_TX` | TWAI TX to `U3` | 40 | `CAN_TX_PIN` | |
| `CAN_RX` | TWAI RX from `U3` | 39 | `CAN_RX_PIN` | |

Firmware SHALL configure the TWAI interface for classic CAN, 11-bit identifiers, normal mode. The validation bit rate is now **1 Mbit/s** (the rate of the PDB's CAN interface; `CAN_KBPS = 1000`). It was 50 kbit/s earlier, with the bench MCP2515 bridge. The drone-side rate is an integration decision and both ends SHALL match. The board's termination resistor is `R63` (120 Ω between `CAN_H1` and `CAN_L1`); on the bench board it was not fitted, so the bus was terminated at the PDB end. Firmware SHALL recover from bus-off automatically.

### 3.6 I2C bus pins

| Schematic Net Name | Function | MCU GPIO | Software variable / object naming | Notes |
|---|---|---|---|---|
| `SDA-0` | I2C0 SDA | 13 | `BUS_SDA[0]` | 400 kHz, 50 ms timeout |
| `SCL-0` | I2C0 SCL | 12 | `BUS_SCL[0]` | |
| `SDA-1` | I2C1 SDA | 1 | `BUS_SDA[1]` | 400 kHz, 50 ms timeout |
| `SCL-1` | I2C1 SCL | 2 | `BUS_SCL[1]` | |

External pull-ups: `R7`, `R8`, `R25`, `R26`.

### 3.7 Logic levels and direction conventions (binary signals)
For every two-state signal, "1" / "HIGH" is the MCU pin at 3.3 V. The direction words (pump / retract) are defined below for the one signal that has one.

| Signal | Pin level | Meaning | Software value |
|---|---|---|---|
| `*_HEATER_TRIG` | HIGH / LOW | Heater MOSFET on / off | duty > 0 / 0 |
| `MOTOR_NSLEEP` | HIGH / LOW | Driver awake / asleep (a LOW pulse ≥ 5 ms clears a fault) | `d1` 1 / 0 |
| `MOTOR_DRIVER_EN` | HIGH / LOW / Hi-Z | Outputs enabled / disabled / released | `d2` 1 / 0 / 2 |
| `MOTOR_NFAULT` | LOW / HIGH | Fault / OK | flag b4 of `ID_SYS` = 1 when OK |
| `MOTOR_DIR` | HIGH / LOW | **Retract / Pump** (see below) | `d3` 1 / 0 (`DIR` flag b3 of `ID_MOTOR`) |
| `SOL_TRIG` | HIGH / LOW | Valve open / closed | `d1` 1 / 0 |
| `FUSE_EN/UVLO` | HIGH / LOW / Hi-Z | Fuse on / cut / released to its divider | `d1` 0 / 1 / 2 |
| `FUSE_PG` | HIGH / LOW | Power good / not good | flag b0 = 1 when good |
| `FUSE_FLT` | LOW / HIGH | Latched fault / none | flag b1 = 1 when faulted |

**Motor direction.** Two named directions are used: **Pump** = `MOTOR_DIR` LOW (`DIR` = 0, the boot default; the lab GUI calls this *Forward*) and **Retract** = `MOTOR_DIR` HIGH (`DIR` = 1; the lab GUI calls this *Back*). The GUI polarity matched the hardware in earlier bench tests. Every command and telemetry field that carries direction SHALL use this meaning.

---

## 4. I2C Topology Mapping

### 4.1 I2C0 address mapping
Index = bit position in the CAN `ID_DEV` live/ok masks.

| Idx | Address | Device | Location | Function | Software variable / object naming |
|---|---|---|---|---|---|
| 0 | `0x28` | `SSCDANN150PG2A3` (`U14`) | Board | Pressure 0 — **after the solenoid** | `Pressure sensor 0` |
| 1 | `0x40` | `INA740BIREMR` (`U9`) | Board | Regulator heater V/I/P/temperature | `INA740 REG heater` |
| 2 | `0x41` | `INA740BIREMR` (`U12`) | Board | Nozzle heater | `INA740 NOZZLE heater` |
| 3 | `0x44` | `SHT45` (`U4`) | Board | Container air temperature / humidity | `SHT45 temp/RH` |
| 4 | `0x45` | `INA740BIREMR` (`U16`) | Board | Air Heater 2 | `INA740 EXTRA heater 4` |
| 5 | `0x48` | `ADS7828EB/250` (`U11`) | Board | 6 thermistors, e-fuse IMON, e-fuse TEMP | `ADS7828 ADC mux` |
| 6 | `0x50` | `24AA02UIDT-I/OT` (`U5`) | Board | Unique ID | `24AA02UID EEPROM` |

### 4.2 I2C1 address mapping

| Idx | Address | Device | Location | Function | Software variable / object naming |
|---|---|---|---|---|---|
| 7 | `0x08` | `SLF3S` (`J6`) | External sensor | Liquid flow and liquid temperature | `Flow sensor` |
| 8 | `0x28` | `SSCDANN150PG2A3` (`U17`) | Board | Pressure 1 | `Pressure sensor 1` |
| 9 | `0x40` | `INA740BIREMR` (`U15`) | Board | Tank heater | `INA740 EXTRA heater 1` |
| 10 | `0x41` | `INA740BIREMR` (`U10`) | Board | No heater fitted (tank thermistor 2 stage) | `INA740 EXTRA heater 2` |
| 11 | `0x44` | `INA740BIREMR` (`U13`) | Board | Air Heater 1 | `INA740 EXTRA heater 3` |

Firmware SHOULD scan for unexpected addresses and report them. The `24AA02UID` answers `0x50`–`0x57`; firmware SHALL use `0x50`.

---

## 5. I2C0 Device Requirements

### 5.1 INA740 heater power monitors — I2C0 `0x40`, `0x41`, `0x45`; I2C1 `0x40`, `0x41`, `0x44`
Device: `INA740BIREMR` (`U9`, `U12`, `U16`, `U15`, `U10`, `U13`). Validation code: A.3.

#### 5.1.1 Configuration / Setup
No register is written; the devices run on their power-on defaults. Alert / limit registers (`DIAG_ALRT` and the limit registers) are not configured yet (14.4).

#### 5.1.2 Voltage, Current, Temperature, Power Measurement
Read and record the following registers (16-bit, MSB first):

| Register | Address | Interpretation |
|---|---|---|
| `MANUFACTURER_ID` | `0x3E` | SHALL read `0x5449`, otherwise the reading is invalid |
| `DEVICE_ID` | `0x3F` | Recorded only |
| `CONFIG` | `0x00` | Recorded only |
| `VBUS` | `0x05` | Unsigned, `3.125 mV/LSB` |
| `DIETEMP` | `0x06` | Signed, bits `15:4`, `0.125 °C/LSB` |
| `CURRENT` | `0x07` | Signed, `1.2 mA/LSB` |

- Power (W) = `Vbus (V) × Current (mA) / 1000`, computed in firmware (the device power register is not read).
- Measurement frequency: once per I2C cycle (≈ 10 Hz in the recorded logs).
- The heater is PWM switched, so one sample is either ≈ 0 or the on-state value. Consumers that need average power SHALL average several samples.

### 5.2 ADS7828 — thermistors and e-fuse analog — I2C0 `0x48`
Device: `ADS7828EB/250` (`U11`). Validation code: A.2.

#### 5.2.1 Configuration / Setup
12-bit, single-ended, internal reference **off** (`PD = 01`); `REF` is tied to `VDD` (3.3 V), so all readings are ratiometric to 3.3 V. There is no configuration register; the mode is set in each command byte.

**Command byte** = `0x80 | (SEL << 4) | (0b01 << 2)`

| Firmware channel | `SEL` | Command byte | Signal |
|---|---|---|---|
| 0 | `000` | `0x84` | `REG_THERM` |
| 1 | `100` | `0xC4` | `NOZZLE_THERM` |
| 2 | `001` | `0x94` | tank thermistor 1 (`EXTRA_THERM1`) |
| 3 | `101` | `0xD4` | tank thermistor 2 (`EXTRA_THERM2`) |
| 4 | `010` | `0xA4` | `EXTRA_THERM3` (air heater thermistor) |
| 5 | `110` | `0xE4` | `EXTRA_THERM4` (unused) |
| 6 | `011` | `0xB4` | `FUSE_IMON` |
| 7 | `111` | `0xF4` | `FUSE_TEMP` |

#### 5.2.2 Measurement
1. Write the command byte, read 2 bytes. **Repeat once and use the second result** (settling).
2. `raw = ((b0 << 8) | b1) & 0x0FFF`.
3. `V = raw × 3.3 / 4096` (channels 6 and 7 are recorded as volts).

Thermistor channels (0–5) were sampled once per control tick (50 Hz); channels 6–7 once per I2C cycle.

#### 5.2.3 Thermistor conversion (channels 0–5)
Each thermistor is the lower leg of a divider with a 10 kΩ pull-up to 3V3 (`R37`, `R39`, `R40`, `R43`, `R44`, `R45`).
1. Valid only if `5 ≤ raw ≤ 4090`; otherwise open/shorted: no temperature.
2. `R = 10000 × raw / (4096 − raw)`
3. `T_K = 1 / (1/298.15 + ln(R / R0) / β)`; `T_C = T_K − 273.15`
4. Validation constants: `β = 3950 K`, `R0 = 10 kΩ` (**assumed** NTC 10 k / B3950; part number to be confirmed). Changeable at runtime (`β` 1000–10000, `R0` 100–1 000 000).
5. First-order low-pass, `τ = 0.144 s`: `T += (1 − exp(−dt/τ)) × (T_new − T)`, `dt` = real time between samples.

### 5.3 SHT45 — I2C0 `0x44`
Device: `SHT45-AD1F-R2` (`U4`). Container (ambient) air temperature and humidity. Validation code: A.2.
- Configuration: none. Command `0xFD` (high-precision single shot), wait 10 ms, read 6 bytes `[T_hi, T_lo, CRC, RH_hi, RH_lo, CRC]`.
- CRC-8, polynomial `0x31`, init `0xFF`, per 2-byte word; a mismatch invalidates the reading.
- `T (°C) = −45 + 175 × raw_T / 65535`; `RH (%) = clamp(−6 + 125 × raw_RH / 65535, 0, 100)`.
- Frequency: once per I2C cycle.

### 5.4 SSC pressure sensors — I2C0 `0x28` (`U14`) and I2C1 `0x28` (`U17`)
Device: `SSCDANN150PG2A3` (0–150 psi gauge, 14-bit pressure, 11-bit temperature, output span 10–90 %). **`U14` is the pressure after the solenoid**; it reads ≈ 0 psi with the solenoid closed. Validation code: A.2.
- Configuration: none. Trigger with an address write (no data), wait 10 ms, read 4 bytes `d[0..3]`.
- `status = d[0] >> 6`: 0 normal, 2 stale (both accepted), 3 diagnostic fault (reading invalid).
- `praw = ((d[0] & 0x3F) << 8) | d[1]`; `traw = (d[2] << 3) | (d[3] >> 5)`.
- `Pressure (psi) = (praw − 1638) × 150 / (14746 − 1638)`; `Temperature (°C) = traw × 200 / 2047 − 50`.
- Record: pressure, temperature, status, raw pressure. Frequency: once per I2C cycle.
- **Gauge sensors.** The `150PG` part measures pressure **relative to the ambient air at its reference port** (0 psi = ambient), not absolute and not differential between two system ports. Both sensors read gauge pressure; absolute pressure = reading + ambient pressure, and the ambient pressure is **not measured** by the board. The reference port SHALL be vented to outside air (not sealed in an enclosure). At altitude ambient pressure falls, so the same absolute pressure reads higher on a gauge sensor.

### 5.5 EEPROM / unique ID — I2C0 `0x50`
Device: `24AA02UIDT-I/OT` (`U5`). Read 6 bytes from register `0xFA`: manufacturer `0x29`, device `0x41`, then a 32-bit big-endian unique ID. A mismatching code invalidates the reading. The EEPROM was **not** used for configuration, calibration or state; the ID was reported on USB only (not on CAN).

---

## 6. I2C1 Device Requirements

### 6.1 SLF3S flow sensor — I2C1 `0x08`
Device: Sensirion SLF3S on `J6`; liquid flow and liquid temperature, **water** calibration. Validation code: A.2.
- Start continuous measurement with `0x36 0x08` (`0x36 0x16` = isopropanol, not used). The sensor NACKs a start while already measuring (e.g. after a board reset), so firmware SHALL first send stop `0x3F 0xF9`, wait 5 ms (result ignored), send start, wait 50 ms. A start NACK invalidates the reading.
- Read 9 bytes: `[flow_hi, flow_lo, CRC, temp_hi, temp_lo, CRC, flags_hi, flags_lo, CRC]` (CRC-8 as 5.3). A short read SHALL clear the "running" state so the stop/start sequence repeats.
- `Flow (ml/min) = int16 / 500`; `Temperature (°C) = int16 / 200`; flags recorded raw.
- Frequency: once per I2C cycle.
- **Flow value is not valid in flight.** The sensor is calibrated for water; the flight liquid is different, so the ml/min and temperature values can be wildly wrong. Software SHALL use the flow sensor **only as a binary flow-confirmed indicator**: a significant change in the reading from its no-flow baseline means flow is confirmed. The change threshold is **not yet defined** (TBD).

### 6.2 SSC pressure sensor `U17` — I2C1 `0x28`
As section 5.4 (Pressure 1).

### 6.3 INA740 `U15`, `U10`, `U13` — I2C1 `0x40`, `0x41`, `0x44`
As section 5.1 (tank heater, the unused stage, Air Heater 1).

### 6.4 I2C robustness
Validation code: A.4. Firmware SHALL keep the sensors reading through brown-outs, hot-plugs and a stuck sensor:
- A device that read successfully last cycle is not re-probed; otherwise an address probe is done first. One failed device SHALL NOT stop the others from being read.
- If a bus has no live device, check SDA/SCL; if either is held LOW run **bus recovery**: end the peripheral, release SDA/SCL, clock SCL up to 9 times (6 µs half period) while SDA is LOW, generate a STOP, re-initialise.
- For a device that answers its address but fails to read (and for the flow sensor even without an answer): at the **3rd** consecutive failure and then every **10th**, send the I2C general-call reset (`0x00 0x06`, flow sensor only, then wait 30 ms) and run bus recovery.
- Slow conversions (SSC, SHT45) were triggered first for all devices, then fast devices read, then the slow results read.

---

## 7. Actuator and Control Requirements

### 7.1 Heaters (6 channels)
Validation code: A.1. All values below that are labelled "validation default" are the values the test code was run with, not integration requirements.

#### 7.1.1 Modes
Per heater: **0 off**, **1 manual** (fixed duty), **2 PID** (closed loop on temperature). Duty = applied PWM duty cycle in %.

#### 7.1.2 Control loop
- Thermistor read, filter, trip check, duty computation and PWM update SHALL occur on a fixed tick; validation: 20 ms (50 Hz). The tick also ran inside every I2C wait so control continued while slow devices converted.
- Manual: `duty = clamp(man, 0, maxDuty)`. Off: 0.

#### 7.1.3 PID (validation structure)
- `err = SP − Tc`; `P = kp × err`
- `I = clamp(I + ki × err × dt, 0, maxDuty)` (clamped integrator)
- `D = −kd × dFilt`, derivative on the measurement, `dFilt += (1 − exp(−dt/0.28 s)) × ((Tc − Tc_prev)/dt − dFilt)`
- `duty = clamp(P + I + D, 0, maxDuty)`; integrator and derivative reset on entering PID.
- Validation defaults per channel (**lost at every reset**): SP 40 °C, kp 3, ki 0.3, kd 0, manual 0 %, **maxDuty 30 %**, maxT 100 °C, PWM 100 Hz. Accepted ranges: SP −20…150 °C, gains 0…1000, maxDuty 0…100 %, maxT 0…150 °C.

#### 7.1.4 Tank dual-thermistor rule (SHALL)
The tank heater (channel 2) has **two thermistors**, ADS7828 channels 2 and 3 (tank thermistors 1 and 2). Regulation and the over-temperature trip for that heater SHALL use the **hotter** of the two. If only one reads, use it; if neither reads, PID mode is a sensor fault. Telemetry still reports each thermistor on its own channel.

#### 7.1.5 Trips (latched)

| Trip | Meaning | Condition | Effect |
|---|---|---|---|
| 0 | none | | |
| 1 | over-temperature | `Tc > maxT` while on | mode → 0, latched |
| 2 | sensor fault | PID mode and no valid `Tc` | mode → 0, latched |
| 3 | lost host | no command/PING within the dead-man time while on | mode → 0, clears on re-enable |

A latched trip SHALL reject re-enabling the heater until cleared. No heater SHALL be switched on while the e-fuse is faulted (7.4).

### 7.2 Stepper motor (liquid pump)
Validation code: A.5.
- **State** (validation defaults): nSLEEP 0 (asleep), ENABLE 0 (off; 1 on; 2 Hi-Z), DIR 0, STL_MODE 0 (0 torque count, 1 stall threshold, 2 learning), stall reporting disabled, target 0 Hz, ramp **20000 Hz/s** (= 6000 rpm/s at 200 full steps/rev).
- **STEP** SHALL be a 50 % duty square wave. The LEDC resolution SHALL depend on frequency so low rates are reachable: `≤ 4000 Hz → 14 bit`, `≤ 60000 Hz → 10 bit`, else 8 bit (8 bit cannot go below ≈ 305 Hz). Below 5 Hz STEP is LOW. Maximum 100 000 Hz. If the LEDC attach/retime fails, STEP SHALL be driven LOW and 0 Hz reported.
- Each tick the actual frequency moves toward the target at `accel × dt`; the real LEDC frequency is read back.
- `STEP Hz = rpm × 200 × microsteps / 60` with microsteps = 2, i.e. `STEP Hz = rpm × 6.667`.
- A driver fault (nFAULT LOW) is cleared by an nSLEEP LOW pulse ≥ 5 ms. With stall reporting disabled a stall does **not** assert nFAULT.
- ENABLE SHALL be forced LOW whenever the e-fuse is faulted.

### 7.3 Solenoid
`SOL_TRIG` HIGH = valve open, LOW at boot. The state reported is the commanded value (not read back from hardware). Opening the valve is visible as a step in pressure 0.

### 7.4 E-fuse `U1` (TPS16851A)
Validation code: A.6.

#### 7.4.1 Control
`FUSE_EN` HIGH at boot. Commands (validation code): **0** power on (EN HIGH); **1** cut (EN LOW, heaters off); **2** release pin (Hi-Z, `R10`/`R12` divider sets EN).
Thresholds: EN/UVLO 1.21 V rising / 1.12 V falling; below 0.42 V the fuse shuts down and clears latched faults; pin max 6 V.

#### 7.4.2 Watchdog
- Disabled while the fuse is cut or Hi-Z. If `FUSE_PG` is HIGH, all fault state clears.
- If `FUSE_PG` is LOW for **≥ 400 ms** with EN driven: set a fault flag, switch all heaters off and (normally) stop and disable the motor; no heater may be enabled and motor ENABLE is held LOW.
- Auto-reset: 1 s after the fault, drive EN LOW for **400 ms**, then HIGH. Retry every 5 s for 5 tries, then every 30 s, until PG is HIGH.
- Reason: a heater or the loaded 24 V buck switching into the soft-starting rail stops the fuse from starting; both must be off for the rail to come up.

#### 7.4.3 Hardware facts used
Values below follow the hardware changes recorded in Linear **ELE-68** (Nebulizer PCB Validation). The netlist `hardware/NebulizerV1.NET` still shows the original schematic values and has not been updated to match (section 14, item 10).

| Item | Schematic netlist | ELE-68 original (as built) | ELE-68 new value |
|---|---|---|---|
| `R21` — `R_IMON` (`FUSE_IMON` to GND) | 3.7 kΩ | 4.53 kΩ | **1.78 kΩ** (calculated 1822.6 Ω) |
| `R19` — `R_ILIM` (`FUSE_ILIM`) | 1.35 kΩ | 1.6 kΩ | **619 Ω** (calculated 652.7 Ω) |
| `R18` — `IREF` resistor | 40.2 kΩ | – | unchanged, 40.2 kΩ (`VIREF` ≈ 1.005 V used in the ELE-68 calculation) |
| `C20` — dVdT capacitor (47 nF) | fitted | fitted | **removed**: the output voltage slews as fast as the device allows |

- `R_IMON = VIREF / (G_IMON × I_OCP)` with `G_IMON` = 18.18 µA/A. With 1.78 kΩ the steady-state trip (`I_TRIP`) is **30.7 A**, and the IMON voltage is `I × 18.18 µA/A × 1.78 kΩ` ≈ **32.4 mV/A** (it was 67 mV/A with the schematic value). The ADC (3.3 V full scale) therefore reads up to ≈ 100 A.
- `R_ILIM` sets the active-current-sharing threshold: **32.6 A** with 619 Ω (the TI calculator recommends keeping it below 20 A).
- Overcurrent protection cannot be disabled. Latched faults (FLT LOW): over-temperature, overcurrent, short circuit, IMON open, IREF short, ITIMER forced high, start-up timeout, FET health, SWEN low. UVLO/UVP/OVP set PG LOW without latching.
- Not changed: ITIMER `C19` 3.3 nF (blanking `t = C × 1.5 V / 2.2 µA` ≈ 2.25 ms), start-up current limit 0.5 A, start-up timeout 6.6 s.

**5 V mux soft-start capacitor (power page, not the e-fuse).** The 5 V power mux `U7` (`TPS2121RUXR`, `+USB_5V0` / `+5V0_DRONE` → `+5V0_MUXO`) has its soft-start (SS) pin (pin 11) on `C26`. The netlist value is **100 nF** (`C26`, 0402). A BOM error made the manufacturer populate a **10 µF** part there; it was replaced by hand with 100 nF, so the board now matches the schematic.

---

## 8. Safety and Control Ownership

### 8.1 Dead-man
Any accepted command or PING feeds a 3 s timer. On expiry: heaters in manual/PID → mode 0 with trip 3, motor STEP stops, solenoid closes; the e-fuse is unaffected. A host that wants outputs to stay on SHALL send a command or PING more often than the timeout.

### 8.2 USB priority (validation board behaviour)
For 3 s after any USB command, CAN control commands receive `BUSY` and are ignored. `OFF` is always honoured; PING is acked but does not feed the dead-man; telemetry runs on both links. The drone integration SHALL treat a `BUSY` ack as "not executed".

### 8.3 Power-up and OFF
At boot all outputs are off (heaters LOW, solenoid LOW, motor disabled and asleep, STEP LOW). `OFF` switches all heaters off, stops the motor and closes the solenoid; it does not change the e-fuse.

### 8.4 Boot diagnostics
The last 4 reset reasons (`esp_reset_reason`), a boot count and a boot-stage breadcrumb are kept in RTC memory and published (CAN `ID_BOOT`, USB `sys`). The hardware brown-out detector SHALL stay **enabled**.

---

## 9. CAN Interface

Source of the constants: `NebCanProto.h` (validation code, Appendix A.7). 11-bit standard IDs, little-endian, classic CAN, 8-byte frames. Validation bit rate 1 Mbit/s (`CAN_KBPS = 1000`; it was 50 kbit/s with the Feather bridge).

### 9.1 Message IDs (lower = higher priority)

| ID | Dir | Name | Content |
|---|---|---|---|
| `0x100` | host → board | `ID_CMD` | Command, `d0` = opcode |
| `0x110` | host → board | `ID_OTA_DATA` | Firmware chunk `[seq24][5 bytes]` |
| `0x200` | board → host | `ID_ACK` | `[op, status, cmd d1..d6]` |
| `0x210` | board → host | `ID_OTA_ACK` | `[next seq24][status][u32 bytes written]` |
| `0x300` | board → host | `ID_SYS` | System / safety flags |
| `0x310 + ch` | board → host | `ID_HEAT` | Heater state, ch 0–5 |
| `0x320 + ch` | board → host | `ID_POWER` | INA740 values, ch 0–5 |
| `0x330` | board → host | `ID_PRESS` | Pressures + temperatures |
| `0x331` | board → host | `ID_ENV` | Flow + SHT45 |
| `0x340` | board → host | `ID_MOTOR` | Stepper state |
| `0x341` | board → host | `ID_MOTOR2` | Stepper target, accel |
| `0x350` | board → host | `ID_ADC` | E-fuse analog, rates |
| `0x360` | board → host | `ID_DEV` | I2C health, CAN error counters |
| `0x700` | board → host | `ID_HB` | Heartbeat, 1 Hz, always |
| `0x701` | board → host | `ID_BOOT` | Reset history, 1 Hz |

### 9.2 Telemetry scheduling
One telemetry period holds **19 frames** (1 SYS, 6 HEAT, 6 POWER, PRESS, ENV, MOTOR, MOTOR2, ADC, DEV), spaced evenly (`period / 19`), never as a burst. Validation period 100 ms (about 190 frames/s, ≈ 2 % of a 1 Mbit/s bus; at 50 kbit/s it was 250 ms for ≈ 25 % load), settable 10–5000 ms, 0 = off. Telemetry pauses during a firmware update; the heartbeat does not.

### 9.3 Frame layouts

| ID | Byte layout |
|---|---|
| `0x300` SYS | 0–3 `u32` uptime ms; 4 flags: b0 `FUSE_PG`, b1 `FUSE_FLT`, b2 fuse cut, b3 solenoid on, b4 motor nFAULT OK, b5 `STL_REP`, b6 dead-man OK, b7 USB owns control; 5 reset reason; 6 heater-on mask; 7 heater-trip mask |
| `0x310+ch` HEAT | 0: b0–1 mode, b2 `T_ok`, b4–6 trip code; 1–2 `i16` temperature °C ×100; 3–4 `i16` setpoint °C ×100; 5–6 `u16` duty % ×100; 7 `u8` sequence |
| `0x320+ch` POWER | 0–1 `u16` Vbus mV; 2–3 `i16` current mA; 4–5 `u16` power W ×100; 6–7 `i16` die temp °C ×10 |
| `0x330` PRESS | `i16` P0 psi ×100, `i16` P1 psi ×100, `i16` T0 °C ×100, `i16` T1 °C ×100 |
| `0x331` ENV | `i16` flow ml/min ×100, `i16` flow-sensor temp °C ×100, `i16` SHT45 °C ×100, `u16` SHT45 %RH ×100 |
| `0x340` MOTOR | 0–3 `u32` STEP Hz; 4–5 `u16` TRQ mV; 6 flags: b0 sleep, b1–2 enable mode, b3 dir, b4 stall-report off, b5 nFAULT OK, b6 `STL_REP`; 7 `STL_MODE` |
| `0x341` MOTOR2 | `u32` target Hz ×10, `u32` accel Hz/s |
| `0x350` ADC | `u16` IMON mV, `u16` fuse TEMP mV, `u16` I2C kHz, `u16` telemetry period ms |
| `0x360` DEV | `u16` live mask, `u16` ok mask (device indices of 4.1/4.2), `u16` last I2C cycle ms, `u8` TWAI TX errors, `u8` TWAI RX errors |
| `0x700` HB | `'N'`, protocol version, OTA slot, flags (b0 pending-verify, b1 OTA active), `u32` uptime ms |
| `0x701` BOOT | 0–3 last four reset reasons (newest first), 4–5 `u16` boot count, 6 flags (b0 brown-out disabled, b1 history valid) |

### 9.4 Commands (`0x100`, `d0` = opcode)

| Op | Name | Arguments | Behaviour |
|---|---|---|---|
| `0x01` | PING | – | Feeds dead-man (not while USB active) |
| `0x02` | OFF | – | All heaters off, motor stop, solenoid closed; always honoured |
| `0x03` | CLEAR_ALL | – | Clear all heater trips |
| `0x04` | FUSE | `d1`: 0 on, 1 cut, 2 Hi-Z (>2 → 1) | 7.4 |
| `0x10` | H_MODE | `d1` ch, `d2` 0/1/2 | Rejected if a trip or fuse fault blocks it |
| `0x11` | H_DUTY | `d1` ch, `u16` % ×100 | Manual duty |
| `0x12` | H_SP | `d1` ch, `i16` °C ×100 | −20…150 °C |
| `0x13` | H_PID | `d1` ch, `u16` kp, ki, kd ×100 | 0…1000 |
| `0x14` | H_LIM | `d1` ch, `u16` max duty % ×100, `i16` max temp °C ×10 | |
| `0x15` | H_FREQ | `d1` ch, `u16` Hz | 1–20000 |
| `0x16` | H_CLEAR | `d1` ch | Clear one trip |
| `0x20` | SOL | `d1` 1 open / 0 close | |
| `0x30` | M_SPEED | `u32` STEP Hz ×10 | 0 = stop, max 100 000 Hz |
| `0x31` | M_ACCEL | `u32` Hz/s | 10…1 000 000 |
| `0x32` | M_CFG | `d1` nSLEEP, `d2` ENABLE 0/1/2, `d3` DIR, `d4` STL_MODE, `d5` stall-report off | |
| `0x33` | M_CLEAR | – | nSLEEP pulse |
| `0x40` | THERM | `u16` β, `u32` R0 Ω | 5.2.3 |
| `0x50` | RATE | `u16` ms | 0 off, else 10–5000 |
| `0x60`–`0x63` | OTA_BEGIN / END / ABORT / INFO | section 10 | |

**ACK** (`0x200`) `[op, status, d1..d6]`; status `0` OK, `1` bad argument, `2` unknown opcode, `3` rejected, `4` busy.

### 9.5 Host-side requirements
The drone software SHALL:
1. Treat the board as present only while a heartbeat (`0x700`) is received within 2–3 s.
2. After the board appears or resets (uptime goes backwards or `0x701` boot count changes), **re-send all configuration**; the board's heater limits (validation default 30 % max duty) are lost at reset and cannot be read back over CAN.
3. Send a command or PING at least every 1 s while any output is on; monitor `DEADMAN_OK` and heater trip codes.
4. Check the ACK of every command; `BUSY`, missing or non-zero status = not executed. Use `OFF` as the stop command.
5. Decode with the scalings of 9.3 and treat `0x7FFF` / `0xFFFF` as no value.
6. Not assume e-fuse state beyond `FUSE_PG`, `FUSE_FLT` and the cut flag; Hi-Z, fault flag and retry count are not on CAN.

---

## 10. Firmware Update over CAN (validated behaviour)

Validation code: A.7 (opcodes) and `tools/can_update.sh`.
1. `OTA_BEGIN` (`u32` size): turns everything off, pauses telemetry, erases the spare application slot.
2. Host sends `0x110` frames `[seq24][5 bytes]`; the board acks every 16 frames (go-back-N).
3. `OTA_END` (`u32` CRC32, polynomial `0xEDB88320`): size and CRC are verified, the boot slot switches, the board reboots.
4. The new image boots pending-verify and SHALL receive **any CAN command within 60 s** or it rolls back.
5. Transfer aborts after 10 s of host silence. Only the application is replaced (bootloader and partition table need USB).

---

## 11. Measurement Frequency Table

This table summarizes the sampling rates. If anything above disagrees with this table, update this table to match.

| Measurement | Frequency | Mandatory / Optional (1) |
|---|---|---|
| Heater thermistors ×6 (temperature, control) | 50 Hz | Mandatory |
| Heater PID / trips / PWM update | 50 Hz | Mandatory |
| Motor ramp / STEP update | 50 Hz | Mandatory |
| E-fuse `PG` / `FLT` watchdog | 50 Hz | Mandatory |
| INA740 voltage, current, power, die temperature ×6 | ≈ 10 Hz (I2C cycle) | Mandatory |
| Pressure 0 (post-solenoid), pressure 1 | ≈ 10 Hz | Mandatory |
| Liquid flow, flow-sensor temperature | ≈ 10 Hz | Mandatory |
| SHT45 temperature / humidity | ≈ 10 Hz | Optional |
| E-fuse IMON, TEMP | ≈ 10 Hz | Mandatory |
| EEPROM unique ID | ≈ 10 Hz on USB only | Optional |
| CAN telemetry period | 100 ms (10–5000 ms settable) | Mandatory |
| CAN heartbeat + boot frame | 1 Hz | Mandatory |
| Dead-man timeout | 3 s | Mandatory |
| E-fuse PG-low debounce / auto-reset pulse | 400 ms / 400 ms | Mandatory |

- Note 1: Mandatory — measurement must be available for operation.

---

## 12. Configuration and Calibration Values

No per-unit calibration is stored (the EEPROM holds only the unique ID). The following are compile-time or runtime values of the validation code, all reset at every boot:

| Value | Validation default | Software variable |
|---|---|---|
| Thermistor β / R0 | 3950 K / 10 kΩ (**assumed**) | `thermBeta`, `thermR0` |
| Thermistor pull-up | 10 kΩ | `RPULL` |
| Heater PID gains, setpoint | kp 3, ki 0.3, kd 0, SP 40 °C | `H[i].kp/ki/kd/sp` |
| Heater max duty / max temperature | 30 % / 100 °C | `H[i].maxDuty`, `H[i].maxT` |
| PWM frequency | 100 Hz | `H[i]` |
| Motor accel | 20000 Hz/s | `M.accel` |
| Telemetry period | 100 ms | `canPeriod` |
| Dead-man | 3000 ms | `DEADMAN_MS` |

---

## 13. Measurement Explanation (Reference ONLY)

This section is for reference only. It explains how raw readings were converted to physical quantities.

| Quantity | Equation |
|---|---|
| Heater power | `P = Vbus(V) × I(mA) / 1000` |
| Thermistor temperature | `R = 10000 × raw / (4096 − raw)`; `T = 1 / (1/298.15 + ln(R/R0)/β) − 273.15` |
| Pressure | `(praw − 1638) × 150 / (14746 − 1638)` psi |
| Flow | `int16 / 500` ml/min; liquid temperature `int16 / 200` °C |
| STEP frequency | `Hz = rpm × 200 × microsteps / 60` (2 microsteps) |
| Pump (reference calc, to be confirmed with the mechanics) | 6.25:1 reduction onto a 1 mm lead screw = 0.16 mm plunger per motor rev; 40 mm bore = 1257 mm²; 40 ml/min = 31.8 mm/min plunger travel = 199 rpm = 1327 STEP Hz at 2 microsteps; 100 rpm ≈ 20 ml/min; rpm does not depend on the microstep setting |
| E-fuse | `IMON(V) = I × 18.18 µA/A × R_IMON` (R_IMON 1.78 kΩ → 32.4 mV/A); `R_IMON = VIREF / (18.18 µA/A × I_OCP)`; ITIMER blanking `t = C × 1.5 V / 2.2 µA`; dVdt `C(nF) = 48 / SR(V/ms)` (no dVdT capacitor fitted after ELE-68) |

---

## 14. Known Gaps and Open Items (update this section first when resolved)

1. `CAN_PROTOCOL.md` still describes `FUSE` as 0/1 only; the code also accepts value 2 (Hi-Z). The code and header now state 1 Mbit/s.
2. Heater max duty / max temperature are not reported over CAN and are lost at reset. Decide: host re-sends after every reset, or firmware stores them.
3. E-fuse fault flag, Hi-Z state and retry count are not on CAN.
4. INA740 ALERT / over-limit configuration is not defined or tested.
5. Thermistor β / R0 are assumptions; confirm against the fitted part.
6. Channel 3 has no heater; only its thermistor (tank thermistor 2) is used. Decide whether its power stage and monitor stay in the design.
7. The motor SHALL run at 2 microsteps (3.3, 7.2): set the `R29`–`R32` strapping accordingly. A stalled pump is not visible in nFAULT, and a dead-man stop looks like a stall.
8. E-fuse start-up with a loaded buck is marginal (0.5 A start-up limit); candidate hardware fixes not done: buck UVLO ≈ 30 V, `R12` change. The dVdT capacitor was **removed** per ELE-68 (the opposite of "slower dVdt"): re-check start-up and inrush.
9. Solenoid state is not read back from hardware.
10. The netlist is out of date against ELE-68 (e-fuse `R19`, `R21` and `C20`): update the schematic, then this document, then the code.

---

## Appendix A. Validation source code (test code — not for direct use in the drone integration)

The excerpts below are copied unchanged from the bring-up firmware `NebulizerLab/NebulizerLab.ino` (commit `5b066bf`) and `NebCanProto.h`. They are the code that produced the validation results in this document. They are included so the software team can see exactly how each device was read and scaled during testing. **They were written for bench validation; the drone integration SHALL NOT take them as a design, and SHALL be implemented from the requirements above.** Line numbers refer to the file at that commit.

### A.1 Heater control tick (thermistor, filter, dual-sensor rule, trips, PID)
`NebulizerLab/NebulizerLab.ino` lines 450–512

```cpp
static void controlTick() {
  uint32_t now = millis();
  if (inTick || now - lastCtl < ctlMs) return;
  inTick = true;
  float dt = lastCtl ? (now - lastCtl) / 1000.0f : ctlMs / 1000.0f;
  if (lastCtl && now - lastCtl > ctlMaxMs) ctlMaxMs = now - lastCtl;
  lastCtl = now; ctlN++;
  fuseWatch(now);

  bool anyOn = false;
  for (auto &h : H) if (h.mode) anyOn = true;
  bool deadman = anyOn && (now - lastPing > DEADMAN_MS);
  motorTick(dt, now - lastPing > DEADMAN_MS);
  if (solOn && now - lastPing > DEADMAN_MS) solSet(0);

  for (int i = 0; i < NHEAT; i++) {
    Heater &h = H[i];
    int raw;
    bool ok = adsRead(h.therm, raw);
    if (ok) thermOk[i]++;
    h.tok = ok && raw >= 5 && raw <= 4090;               // outside = open / shorted thermistor
    h.raw = ok ? raw : -1;
    if (h.tok) {
      h.R = RPULL * raw / (4096.0f - raw);               // ratiometric (REF = VDD)
      float Tn = 1.0f / (1.0f / 298.15f + logf(h.R / thermR0) / thermBeta) - 273.15f;
      h.T = h.tvalid ? h.T + (1.0f - expf(-dt / 0.144f)) * (Tn - h.T) : Tn;   // low-pass, tau 0.144 s (independent of loop rate)
      h.tvalid = true;
    } else { h.tvalid = false; }

    // Control temperature. The air tank (extra1, index 2) has a second thermistor on extra2 (index 3):
    // it regulates and over-temp-trips on the HOTTER of the two, so the tank cannot run away at either sensor.
    // If only one of the two reads, that one is used; if neither does, it is a sensor fault.
    float Tc = h.T; bool cok = h.tok;
    if (i == 2) {
      const Heater &x = H[3];                            // index 3 is updated one tick later: uses its previous (20 ms old) reading
      bool xok = x.tok && x.tvalid;
      if (xok && (!cok || x.T > Tc)) { Tc = x.T; cok = true; }
    }

    if (deadman && h.mode) { h.mode = 0; h.trip = 3; }
    if (cok && Tc > h.maxT && h.mode) { h.mode = 0; h.trip = 1; }
    if (h.mode == 2 && !cok) { h.mode = 0; h.trip = 2; }

    float out = 0;
    if (h.mode == 1) {
      out = h.man; h.p = h.i = h.d = 0;
    } else if (h.mode == 2) {
      float err = h.sp - Tc;
      h.p = h.kp * err;
      h.iTerm = clampf(h.iTerm + h.ki * err * dt, 0, h.maxDuty);   // clamped integrator = anti-windup
      float dm = (Tc - h.lastT) / dt;
      h.dFilt += (1.0f - expf(-dt / 0.28f)) * (dm - h.dFilt);                            // derivative on measurement, filtered
      h.d = -h.kd * h.dFilt;
      h.i = h.iTerm;
      out = h.p + h.i + h.d;
      h.lastT = Tc;
    } else { h.p = h.i = h.d = 0; }
    h.duty = clampf(out, 0, h.maxDuty);
    if (h.mode == 0) h.duty = 0;
    applyPwm(h);
  }
  inTick = false;
}
```

### A.2 Device reads (ADS7828 thermistor ADC, SHT45, EEPROM ID, INA740, SSC pressure, SLF3S flow)
`NebulizerLab/NebulizerLab.ino` lines 249–257

```cpp
static bool adsRead(int ch, int &raw) {            // PD=01: internal ref off (REF tied to VDD); 2 reads for settling
  uint8_t cmd = 0x80 | (ADS_SEL[ch] << 4) | (0b01 << 2), d[2];
  for (int k = 0; k < 2; k++) {
    if (!writeCmd(Wire, ADS_ADDR, &cmd, 1) || !readBytes(Wire, ADS_ADDR, 2, d)) return false;
  }
  raw = ((d[0] << 8) | d[1]) & 0x0FFF;
  return true;
}

```

```cpp
static bool probeSHT45(TwoWire &w, uint8_t a, Reading &r) {
  uint8_t d[6]; const uint8_t c[1] = {0xFD};
  if (g_pre) { uint32_t t = g_pre; g_pre = 0; if (millis() - t < 10) waitMs(10 - (millis() - t)); }
  else { if (!writeCmd(w, a, c, 1)) return false; waitMs(10); }
  if (!readBytes(w, a, 6, d)) return false;
  if (crc8(d, 2) != d[2] || crc8(d + 3, 2) != d[5]) { r.note = "CRC error"; return false; }
  r.add("Temperature (C)", -45.0f + 175.0f * (((d[0] << 8) | d[1]) / 65535.0f));
  r.add("Humidity (%RH)", constrain(-6.0f + 125.0f * (((d[3] << 8) | d[4]) / 65535.0f), 0.0f, 100.0f));
  return true;
}
static bool probeEEPROM(TwoWire &w, uint8_t a, Reading &r) {
  uint8_t id[6];
  if (!readReg(w, a, 0xFA, 6, id)) return false;
  r.add("Mfr code (0x29 ok)", id[0]);
  r.add("Device code (0x41 ok)", id[1]);
  r.add("UID (32-bit, dec)", (float)(((uint32_t)id[2] << 24) | (id[3] << 16) | (id[4] << 8) | id[5]));
  if (!(id[0] == 0x29 && id[1] == 0x41)) { r.note = "unexpected ID"; return false; }
  return true;
}
static bool probeINA740(TwoWire &w, uint8_t a, Reading &r) {
  uint16_t mfr, dev, cfg, vb, dt, cur;
  if (!readReg16(w, a, 0x3E, mfr) || !readReg16(w, a, 0x3F, dev) || !readReg16(w, a, 0x00, cfg) ||
      !readReg16(w, a, 0x05, vb) || !readReg16(w, a, 0x06, dt) || !readReg16(w, a, 0x07, cur)) return false;
  float vbus = vb * 0.003125f, mA = (int16_t)cur * 1.2f;
  r.add("Bus voltage (V)", vbus);
  r.add("Current (mA)", mA);
  r.add("Power (W)", vbus * mA / 1000.0f);
  r.add("Die temp (C)", ((int16_t)dt / 16) * 0.125f);
  r.add("Config", cfg);
  r.add("Device ID", dev);
  if (mfr != 0x5449) { r.note = "bad MFR_ID"; return false; }
  return true;
}
static bool probeSSC(TwoWire &w, uint8_t a, Reading &r) {
  uint8_t d[4];
  if (g_pre) { uint32_t t = g_pre; g_pre = 0; if (millis() - t < 10) waitMs(10 - (millis() - t)); }
  else { w.beginTransmission(a); if (w.endTransmission() != 0) return false; waitMs(10); }
  if (!readBytes(w, a, 4, d)) return false;
  int status = d[0] >> 6, praw = ((d[0] & 0x3F) << 8) | d[1], traw = (d[2] << 3) | (d[3] >> 5);
  r.add("Pressure (psi)", (praw - OUT_MIN) * (P_MAX - P_MIN) / (OUT_MAX - OUT_MIN) + P_MIN);
  r.add("Temperature (C)", traw * 200.0f / 2047.0f - 50.0f);
  r.add("Status (0=ok)", status);
  r.add("Pressure raw", praw);
  if (status == 3) r.note = "diagnostic fault";
  return status == 0 || status == 2;
}
static bool probeADS7828(TwoWire &w, uint8_t a, Reading &r) {
  for (int ch = 0; ch < 8; ch++) {
    int raw;
    if (!adsRead(ch, raw)) return false;
    r.add(ADS_NAMES[ch], raw * 3.3f / 4096.0f);                // volts
  }
  return true;
}
static bool probeFlow(TwoWire &w, uint8_t a, Reading &r) {
  uint8_t d[9];
  if (!flowRunning) {                                           // (re)start after plug-in
    writeCmd(w, a, FLOW_STOP_CMD, 2); waitMs(5);                // ignore the result: harmless if it was not measuring
    if (!writeCmd(w, a, FLOW_START_CMD, 2)) { r.note = "start NACK"; return false; }
    waitMs(50);
    flowRunning = true;
  }
  if (!readBytes(w, a, 9, d)) { flowRunning = false; return false; }
  if (crc8(d, 2) != d[2] || crc8(d + 3, 2) != d[5]) { r.note = "CRC error"; return false; }
  r.add("Flow (ml/min)", (int16_t)((d[0] << 8) | d[1]) / FLOW_SCALE);
  r.add("Temperature (C)", (int16_t)((d[3] << 8) | d[4]) / FLOW_TEMP_SCALE);
  r.add("Flags", (d[6] << 8) | d[7]);
  return true;
}

typedef bool (*ProbeFn)(TwoWire &, uint8_t, Reading &);
struct Dev { uint8_t bus, addr; const char *ref, *name; ProbeFn probe; };
static const Dev DEVS[] = {
  {0, 0x28, "U14", "Pressure sensor 0", probeSSC},
  {0, 0x40, "U9",  "INA740 REG heater", probeINA740},
  {0, 0x41, "U12", "INA740 NOZZLE heater", probeINA740},
  {0, 0x44, "U4",  "SHT45 temp/RH", probeSHT45},
  {0, 0x45, "U16", "INA740 EXTRA heater 4", probeINA740},
  {0, 0x48, "U11", "ADS7828 ADC mux", probeADS7828},
  {0, 0x50, "U5",  "24AA02UID EEPROM", probeEEPROM},
  {1, 0x08, "J6",  "Flow sensor", probeFlow},
  {1, 0x28, "U17", "Pressure sensor 1", probeSSC},
  {1, 0x40, "U15", "INA740 EXTRA heater 1", probeINA740},
  {1, 0x41, "U10", "INA740 EXTRA heater 2", probeINA740},
```

(`NebulizerLab/NebulizerLab.ino` lines 530–613, continues the excerpt above.)

### A.3 INA740 read
See `probeINA740` inside A.2 (lines 549–561).

### A.4 I2C helpers, CRC-8 and bus recovery
`NebulizerLab/NebulizerLab.ino` lines 199–243

```cpp
static void busInit(int b) {
  TwoWire &w = busRef(b);
  w.end();
  w.begin(BUS_SDA[b], BUS_SCL[b], i2cHz);
  w.setTimeOut(50);
}
// Free a bus where a slave holds SDA low (interrupted transaction): clock SCL up to 9 times, then issue a STOP, then re-init the peripheral.
static void busRecover(int b) {
  busRef(b).end();
  const int sda = BUS_SDA[b], scl = BUS_SCL[b];
  pinMode(sda, INPUT); pinMode(scl, INPUT);
  for (int i = 0; i < 9 && !digitalRead(sda); i++) {
    pinMode(scl, OUTPUT); digitalWrite(scl, LOW); delayMicroseconds(6);
    pinMode(scl, INPUT); delayMicroseconds(6);
  }
  pinMode(sda, OUTPUT); digitalWrite(sda, LOW); delayMicroseconds(6);      // STOP: SDA rises while SCL is high
  pinMode(scl, INPUT); delayMicroseconds(6);
  pinMode(sda, INPUT); delayMicroseconds(6);
  busInit(b);
}
static uint32_t i2cRecoveries[2] = {0, 0};
static uint8_t crc8(const uint8_t *d, int n) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  return crc;
}
static bool readBytes(TwoWire &w, uint8_t a, uint8_t n, uint8_t *buf) {
  if (w.requestFrom((int)a, (int)n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = w.read();
  return true;
}
static bool readReg(TwoWire &w, uint8_t a, uint8_t reg, uint8_t n, uint8_t *buf) {
  w.beginTransmission(a); w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  return readBytes(w, a, n, buf);
}
static bool readReg16(TwoWire &w, uint8_t a, uint8_t reg, uint16_t &v) {
  uint8_t b[2];
  if (!readReg(w, a, reg, 2, b)) return false;
  v = ((uint16_t)b[0] << 8) | b[1];
  return true;
}
```

### A.5 Stepper pins, STEP generation and ramp
`NebulizerLab/NebulizerLab.ino` lines 155–189

```cpp
static void motorApplyPins() {
  pinMode(PIN_M_SLEEP, OUTPUT); digitalWrite(PIN_M_SLEEP, M.sleepHi ? HIGH : LOW);
  if (M.en == 2 && (!fuseBad || fuseKeepMotor)) pinMode(PIN_M_EN, INPUT); else { pinMode(PIN_M_EN, OUTPUT); digitalWrite(PIN_M_EN, (M.en && (!fuseBad || fuseKeepMotor)) ? HIGH : LOW); }   // never energize the motor while the e-fuse rail is not up
  pinMode(PIN_M_DIR, OUTPUT); digitalWrite(PIN_M_DIR, M.dir ? HIGH : LOW);
  if (M.stl == 2) pinMode(PIN_M_STLMODE, INPUT); else { pinMode(PIN_M_STLMODE, OUTPUT); digitalWrite(PIN_M_STLMODE, M.stl ? HIGH : LOW); }
  if (M.stlDis) { pinMode(PIN_M_STLREP, OUTPUT); digitalWrite(PIN_M_STLREP, LOW); } else pinMode(PIN_M_STLREP, INPUT);
}
static void motorStepOut(float hz) {                 // STEP = 50 % square wave via LEDC (8 bit)
  if (hz < 5) {                                       // below LEDC range: no STEP pulses
    if (M.stepAttached) { ledcDetach(PIN_M_STEP); M.stepAttached = false; }
    pinMode(PIN_M_STEP, OUTPUT); digitalWrite(PIN_M_STEP, LOW); M.realHz = 0; return;
  }
  // LEDC divider is limited (clk 80 MHz / (1024 * 2^res)): 8 bit cannot go below ~305 Hz, which silently killed slow STEP rates
  // (attach failed, then every later change was ignored). Pick the resolution per band: 14 bit 5 Hz..4.8 kHz, 10 bit to 78 kHz, 8 bit above.
  uint32_t f = (uint32_t)(hz > 100000 ? 100000 : hz);
  uint8_t res = f <= 4000 ? 14 : (f <= 60000 ? 10 : 8);
  if (!M.stepAttached) {
    if (!ledcAttach(PIN_M_STEP, f, res)) { pinMode(PIN_M_STEP, OUTPUT); digitalWrite(PIN_M_STEP, LOW); M.realHz = 0; return; }
    M.stepAttached = true;
  } else if (ledcChangeFrequency(PIN_M_STEP, f, res) == 0) {
    ledcDetach(PIN_M_STEP); M.stepAttached = false; pinMode(PIN_M_STEP, OUTPUT); digitalWrite(PIN_M_STEP, LOW); M.realHz = 0; return;
  }
  ledcWrite(PIN_M_STEP, 1u << (res - 1));              // 50 % duty
  M.realHz = ledcReadFreq(PIN_M_STEP);
}
static void motorStop() { M.target = 0; M.cur = 0; motorStepOut(0); }
static void motorSafeOff() { motorStop(); M.en = 0; M.sleepHi = 0; motorApplyPins(); }   // driver disabled + asleep: no load on the 24 V buck during an e-fuse start
static void motorTick(float dt, bool deadman) {
  if (deadman && (M.target > 0 || M.cur > 0)) motorStop();
  if (M.cur == M.target) return;
  float d = M.accel * dt;
  if (M.target > M.cur) M.cur = min(M.target, M.cur + d); else M.cur = max(M.target, M.cur - d);
  motorStepOut(M.cur);
}
static void motorInit() { motorApplyPins(); pinMode(PIN_M_STEP, OUTPUT); digitalWrite(PIN_M_STEP, LOW); }
```

### A.6 E-fuse control and watchdog
`NebulizerLab/NebulizerLab.ino` lines 349–354

```cpp
static void fuseSet(int v) {
  fuseInhibit = (v == 1);                            // 1 = cut power (FUSE_EN low), 0 = power on (FUSE_EN driven high), 2 = release the pin (Hi-Z: only the R10/R12 divider sets EN/UVLO)
  fuseHiZ = (v == 2);
  if (v == 1) { for (int i = 0; i < NHEAT; i++) setMode(i, 0); fuseKeepMotor = true; }   // cutting power: heaters off; the motor is left as it is (test mode, cleared when PG is high again)
  if (v == 2) { pinMode(PIN_FUSE_EN, INPUT); return; }
  pinMode(PIN_FUSE_EN, OUTPUT); digitalWrite(PIN_FUSE_EN, fuseInhibit ? LOW : HIGH);
```

```cpp
static bool inTick = false;
// E-fuse watchdog. If PG stays low while FUSE_EN is driven high, the rail is not up: switch every heater off (a heater FET switching into the
// soft-starting rail pulls it back down and the fuse can never start, see the 23 Nov log), then pulse EN low 0.4 s (below the 0.42 V shutdown
// threshold, which clears a latched fault) and drive it high again. Retries every 5 s (first 5 tries), then every 30 s. Cleared as soon as PG is high.
static uint32_t fuseRetryCount = 0;
static void fuseWatch(uint32_t now) {
  static uint32_t lowSince = 0, nextRetry = 0, pulseEnd = 0; static uint8_t tries = 0;
  if (fuseInhibit || fuseHiZ) { lowSince = 0; pulseEnd = 0; nextRetry = 0; fuseBad = false; tries = 0; return; }
  if (pulseEnd) {
    if ((int32_t)(now - pulseEnd) >= 0) { digitalWrite(PIN_FUSE_EN, HIGH); pulseEnd = 0; lowSince = now; nextRetry = now + (tries < 5 ? 5000 : 30000); }
    return;
  }
  if (digitalRead(PIN_FUSE_PG)) { lowSince = 0; nextRetry = 0; fuseBad = false; tries = 0; fuseKeepMotor = false; return; }
  if (!lowSince) lowSince = now;
  if (now - lowSince < 400) return;                    // PG needs a moment to rise after a normal start
  if (!fuseBad && !fuseKeepMotor) motorSafeOff();
  fuseBad = true;
  for (int i = 0; i < NHEAT; i++) if (H[i].mode) setMode(i, 0);
  if (!nextRetry) nextRetry = now + 1000;
  if ((int32_t)(now - nextRetry) >= 0) {
    if (!fuseKeepMotor) motorSafeOff();
    pinMode(PIN_FUSE_EN, OUTPUT); digitalWrite(PIN_FUSE_EN, LOW);
    pulseEnd = now + 400; tries++; fuseRetryCount++;
  }
}
```

(lines 425–449)

### A.7 CAN telemetry packing and command handler
`NebulizerLab/NebulizerLab.ino` lines 910–972

```cpp
static void canTelemFrame(int k) {                    // build and send telemetry frame k (0..N_TELEM_FRAMES-1)
  static uint8_t seq = 0; uint8_t d[8] = {0}; uint32_t id; uint32_t now = millis();
  if (k == 0) {
    id = nc::ID_SYS; nc::put32(d, now);
    d[4] = (digitalRead(PIN_FUSE_PG) ? nc::SF_FUSE_PG : 0) | (digitalRead(PIN_FUSE_FLT) ? nc::SF_FUSE_FLT : 0) |
           (fuseInhibit ? nc::SF_INHIBIT : 0) | (solOn ? nc::SF_SOL : 0) | (digitalRead(PIN_DRV_NFAULT) ? nc::SF_NFAULT_OK : 0) |
           (digitalRead(PIN_M_STLREP) ? nc::SF_STL_REP : 0) | (now - lastPing < DEADMAN_MS ? nc::SF_DEADMAN_OK : 0) |
           (usbActive() ? nc::SF_USB_ACTIVE : 0);
    d[5] = (uint8_t)esp_reset_reason();
    for (int i = 0; i < NHEAT; i++) { if (H[i].mode) d[6] |= 1 << i; if (H[i].trip) d[7] |= 1 << i; }
  } else if (k <= 6) {
    int i = k - 1; Heater &h = H[i]; id = nc::ID_HEAT + i;
    d[0] = (h.mode & 3) | (h.tok ? 4 : 0) | ((h.trip & 7) << 4);
    nc::put16(d + 1, (uint16_t)s16(h.tvalid ? h.T : NAN, 100)); nc::put16(d + 3, (uint16_t)s16(h.sp, 100));
    nc::put16(d + 5, (uint16_t)constrain(lroundf(h.duty * 100), 0L, 10000L)); d[7] = seq++;
  } else if (k <= 12) {
    int i = k - 7; id = nc::ID_POWER + i;
    nc::put16(d, u16s(cache.vbus[i], 1000)); nc::put16(d + 2, (uint16_t)s16(cache.ma[i], 1));
    nc::put16(d + 4, u16s(cache.pw[i], 100)); nc::put16(d + 6, (uint16_t)s16(cache.die[i], 10));
  } else if (k == 13) {
    id = nc::ID_PRESS; nc::put16(d, (uint16_t)s16(cache.p[0], 100)); nc::put16(d + 2, (uint16_t)s16(cache.p[1], 100));
    nc::put16(d + 4, (uint16_t)s16(cache.pt[0], 100)); nc::put16(d + 6, (uint16_t)s16(cache.pt[1], 100));
  } else if (k == 14) {
    id = nc::ID_ENV; nc::put16(d, (uint16_t)s16(cache.flow, 100)); nc::put16(d + 2, (uint16_t)s16(cache.flowT, 100));
    nc::put16(d + 4, (uint16_t)s16(cache.shtT, 100)); nc::put16(d + 6, u16s(cache.rh, 100));
  } else if (k == 15) {
    id = nc::ID_MOTOR; nc::put32(d, (uint32_t)lroundf(M.cur)); nc::put16(d + 4, (uint16_t)analogReadMilliVolts(PIN_M_TRQ));
    d[6] = (M.sleepHi ? 1 : 0) | ((M.en & 3) << 1) | (M.dir ? 8 : 0) | (M.stlDis ? 16 : 0) |
           (digitalRead(PIN_DRV_NFAULT) ? 32 : 0) | (digitalRead(PIN_M_STLREP) ? 64 : 0);
    d[7] = M.stl;
  } else if (k == 16) {
    id = nc::ID_MOTOR2; nc::put32(d, (uint32_t)lroundf(M.target * 10)); nc::put32(d + 4, (uint32_t)lroundf(M.accel));
  } else if (k == 17) {
    id = nc::ID_ADC; nc::put16(d, u16s(cache.imon, 1000)); nc::put16(d + 2, u16s(cache.ftemp, 1000));
    nc::put16(d + 4, (uint16_t)(i2cHz / 1000)); nc::put16(d + 6, (uint16_t)canPeriod);
  } else {
    twai_status_info_t st = {}; twai_get_status_info(&st);
    id = nc::ID_DEV; nc::put16(d, cache.live); nc::put16(d + 2, cache.ok); nc::put16(d + 4, (uint16_t)lastCycleMs);
    d[6] = st.tx_error_counter > 255 ? 255 : st.tx_error_counter; d[7] = st.rx_error_counter > 255 ? 255 : st.rx_error_counter;
  }
  canSendEx(id, d, 8, false);
}
static void canTelemTick() {                          // spreads one telemetry period across all frames (no TX bursts)
  otaHousekeeping();
  if (!canOn || canMode == 1) return;
  uint32_t now = millis();
  static uint32_t lastHb = 0, lastF = 0; static int k = 0;
  if (now - lastHb >= 1000) {
    lastHb = now; { uint8_t b[8] = {rtcReasons[0], rtcReasons[1], rtcReasons[2], rtcReasons[3], 0, 0,
#ifdef DISABLE_BROWNOUT
      1
#else
      0
#endif
      | (rtcHistoryValid ? 2 : 0), 0}; nc::put16(b + 4, rtcBoots); canSendEx(nc::ID_BOOT, b, 8, false); }
    uint8_t d[8] = {'N', nc::PROTO_VER, (uint8_t)runningSlot(), (uint8_t)((otaPending ? 1 : 0) | (otaOn ? 2 : 0)), 0, 0, 0, 0}; nc::put32(d + 4, now); canSendEx(nc::ID_HB, d, 8, false);
  }
  if (!canPeriod) return;
  uint32_t gapUs = canPeriod * 1000UL / nc::N_TELEM_FRAMES;      // exact spacing, catch-up after long I2C stretches
  uint32_t us = micros();
  if (us - lastF > 20UL * gapUs) lastF = us - gapUs;               // resync after a long stall (never burst more than a few frames)
  for (int sent = 0; sent < 2 && (uint32_t)(us - lastF) >= gapUs; sent++) { lastF += gapUs; canTelemFrame(k); k = (k + 1) % nc::N_TELEM_FRAMES; }
}
```

```cpp
static void canAck(uint8_t op, uint8_t st, const uint8_t *args) {
  uint8_t d[8] = {op, st, 0, 0, 0, 0, 0, 0};
  if (args) memcpy(d + 2, args, 6);
  canSendEx(nc::ID_ACK, d, 8, true);
}
static void canOnFrame(const twai_message_t &m) {
  if (m.identifier == nc::ID_OTA_DATA && !m.extd && m.data_length_code == 8) { otaData(m.data); return; }
  if (m.extd || m.identifier != nc::ID_CMD || m.data_length_code < 1) return;
  uint8_t a[8] = {0}; memcpy(a, m.data, m.data_length_code > 8 ? 8 : m.data_length_code);
  const int n = m.data_length_code;
  const uint8_t op = a[0]; uint8_t st = nc::ST_OK;
  canHostSeen = true;                                 // a real host is on the bus (confirms a freshly updated image)
  if (op == nc::OP_OFF) { allOff(); lastPing = millis(); canAck(op, st, a + 1); return; }   // safety: always honoured
  if (op == nc::OP_OTA_INFO) { uint8_t d[8] = {op, 0, (uint8_t)runningSlot(), (uint8_t)((otaPending ? 1 : 0) | (otaOn ? 2 : 0)), 0, 0, 0, 0}; nc::put32(d + 4, buildId); canSendEx(nc::ID_ACK, d, 8, true); return; }
  if (usbActive()) { canAck(op, op == nc::OP_PING ? nc::ST_OK : nc::ST_BUSY, a + 1); return; }   // USB has priority
  lastPing = millis();                                // CAN controls while USB is idle: any command feeds the dead-man
  const int ch = a[1];
  auto needCh = [&](int len) { return n >= len && ch >= 0 && ch < NHEAT; };
  switch (op) {
    case nc::OP_PING: break;
    case nc::OP_CLEAR_ALL: for (auto &h : H) if (h.trip) h.trip = 0; break;
    case nc::OP_FUSE: if (n < 2) { st = nc::ST_BAD_ARG; break; } fuseSet(a[1] > 2 ? 1 : a[1]); break;
    case nc::OP_H_MODE: if (!needCh(3) || a[2] > 2) { st = nc::ST_BAD_ARG; break; }
      setMode(ch, a[2]); if (H[ch].mode != a[2]) st = nc::ST_REJECTED; break;           // latched trip: clear it first
    case nc::OP_H_DUTY: if (!needCh(4)) { st = nc::ST_BAD_ARG; break; } H[ch].man = clampf(nc::get16(a + 2) / 100.0f, 0, 100); break;
    case nc::OP_H_SP: if (!needCh(4)) { st = nc::ST_BAD_ARG; break; } H[ch].sp = clampf(nc::geti16(a + 2) / 100.0f, -20, 150); break;
    case nc::OP_H_PID: if (!needCh(8)) { st = nc::ST_BAD_ARG; break; }
      H[ch].kp = clampf(nc::get16(a + 2) / 100.0f, 0, 1000); H[ch].ki = clampf(nc::get16(a + 4) / 100.0f, 0, 1000);
      H[ch].kd = clampf(nc::get16(a + 6) / 100.0f, 0, 1000); break;
    case nc::OP_H_LIM: if (!needCh(6)) { st = nc::ST_BAD_ARG; break; }
      H[ch].maxDuty = clampf(nc::get16(a + 2) / 100.0f, 0, 100); H[ch].maxT = clampf(nc::geti16(a + 4) / 10.0f, 0, 150); break;
    case nc::OP_H_FREQ: if (!needCh(4)) { st = nc::ST_BAD_ARG; break; } heaterFreq(ch, nc::get16(a + 2)); break;
    case nc::OP_H_CLEAR: if (!needCh(2)) { st = nc::ST_BAD_ARG; break; } H[ch].trip = 0; break;
    case nc::OP_SOL: if (n < 2) { st = nc::ST_BAD_ARG; break; } solSet(a[1]); break;
    case nc::OP_M_SPEED: if (n < 5) { st = nc::ST_BAD_ARG; break; } M.target = clampf(nc::get32(a + 1) / 10.0f, 0, 100000); break;
    case nc::OP_M_ACCEL: if (n < 5) { st = nc::ST_BAD_ARG; break; } M.accel = clampf((float)nc::get32(a + 1), 10, 1000000); break;
    case nc::OP_M_CFG: if (n < 6 || a[2] > 2 || a[4] > 2) { st = nc::ST_BAD_ARG; break; }
      M.sleepHi = a[1] ? 1 : 0; if (!M.sleepHi) motorStop();
      M.en = a[2]; if (!M.en) motorStop();
      M.dir = a[3] ? 1 : 0; M.stl = a[4]; M.stlDis = a[5] ? 1 : 0; motorApplyPins(); break;
    case nc::OP_M_CLEAR: digitalWrite(PIN_M_SLEEP, LOW); delay(5); digitalWrite(PIN_M_SLEEP, M.sleepHi ? HIGH : LOW); break;
    case nc::OP_THERM: if (n < 7) { st = nc::ST_BAD_ARG; break; }
      thermBeta = clampf(nc::get16(a + 1), 1000, 10000); thermR0 = clampf((float)nc::get32(a + 3), 100, 1000000); break;
    case nc::OP_RATE: { if (n < 3) { st = nc::ST_BAD_ARG; break; } uint16_t v = nc::get16(a + 1);
      if (v == 0 || (v >= 10 && v <= 5000)) canPeriod = v; else st = nc::ST_BAD_ARG; break; }
    case nc::OP_OTA_BEGIN: if (n < 5) { st = nc::ST_BAD_ARG; break; } st = otaBegin(nc::get32(a + 1)); break;
    case nc::OP_OTA_END: if (n < 5) { st = nc::ST_BAD_ARG; break; } st = otaEnd(nc::get32(a + 1)); break;
    case nc::OP_OTA_ABORT: otaAbort(); break;
    default: st = nc::ST_UNKNOWN;
```

(lines 857–905, command handler)

`NebCanProto.h` (complete, as of the PDB tests: `CAN_KBPS = 1000`):

```cpp
// Nebulizer board CAN protocol v1  (see CAN_PROTOCOL.md).
// 11-bit standard IDs, 1 Mbit/s, all multi-byte fields little-endian.
// Canonical copy lives in bringup/; identical copies sit in NebulizerLab/, FeatherCanBridge/ and PdbCanTest/ (keep them in sync).
#pragma once
#include <stdint.h>
#include <string.h>

namespace nc {
static const uint8_t PROTO_VER = 1;
// Bus speed shared by the board and the host (PDB test firmware or Feather); compile-time, both must match. 1 Mbit/s = the PDB firmware speed.
static const int CAN_KBPS = 1000;
static const int DEFAULT_PERIOD_MS = CAN_KBPS >= 250 ? 100 : 250;   // telemetry period: 19 frames per period must fit the bus (~25 % load)
static const int NHEAT = 6;

// ---- IDs (lower = higher priority)
static const uint16_t ID_CMD    = 0x100;   // host  -> board: command (d0 = opcode)
static const uint16_t ID_OTA_DATA = 0x110; // host -> board: firmware chunk [seq24 LE][5 data bytes]
static const uint16_t ID_ACK    = 0x200;   // board -> host : [op, status, echo of cmd d1..d6]
static const uint16_t ID_OTA_ACK = 0x210; // board -> host: [next seq24][status][u32 bytes written]
static const uint16_t ID_SYS    = 0x300;   // board -> host : system / safety flags
static const uint16_t ID_HEAT   = 0x310;   // + channel 0..5 : heater state
static const uint16_t ID_POWER  = 0x320;   // + channel 0..5 : INA740 power monitor
static const uint16_t ID_PRESS  = 0x330;   // pressure x2 + their temperatures
static const uint16_t ID_ENV    = 0x331;   // flow sensor + SHT45
static const uint16_t ID_MOTOR  = 0x340;   // stepper driver state
static const uint16_t ID_MOTOR2 = 0x341;   // stepper target / accel
static const uint16_t ID_ADC    = 0x350;   // e-fuse analog + rates
static const uint16_t ID_DEV    = 0x360;   // I2C device health + CAN error counters
static const uint16_t ID_BOOT   = 0x701;   // 1 Hz with the heartbeat: last 4 reset reasons (newest first), boot count, flags (b0 brown-out reset disabled, b1 history valid)
static const uint16_t ID_HB     = 0x700;   // 1 Hz heartbeat (always, even if telemetry is off)
static const int OTA_PAYLOAD = 5, OTA_WINDOW = 16, OTA_BLOCK = 4000;   // bytes per frame, frames per ack, bytes per PC->Feather block
enum : uint8_t { OTA_OK = 0, OTA_ERR_WRITE = 1, OTA_ERR_VERIFY = 2, OTA_ERR_STATE = 3 };
static const int N_TELEM_FRAMES = 1 + 6 + 6 + 2 + 2 + 1 + 1;   // frames per telemetry period (19)

// ---- opcodes (command d0)
enum : uint8_t {
  OP_PING = 0x01,        // no args (every command also feeds the 3 s dead-man)
  OP_OFF = 0x02,         // all heaters off, motor stopped, solenoid closed
  OP_CLEAR_ALL = 0x03,   // clear all heater trips
  OP_FUSE = 0x04,        // d1: 1 = cut power (FUSE_EN low), 0 = power on
  OP_H_MODE = 0x10,      // d1 ch, d2 mode (0 off, 1 manual, 2 pid)
  OP_H_DUTY = 0x11,      // d1 ch, u16 duty x100 (%)
  OP_H_SP = 0x12,        // d1 ch, i16 setpoint x100 (C)
  OP_H_PID = 0x13,       // d1 ch, u16 kp x100, u16 ki x100, u16 kd x100
  OP_H_LIM = 0x14,       // d1 ch, u16 max duty x100 (%), i16 max temp x10 (C)
  OP_H_FREQ = 0x15,      // d1 ch, u16 PWM Hz
  OP_H_CLEAR = 0x16,     // d1 ch: clear that heater's trip
  OP_SOL = 0x20,         // d1: 1 = on (active high), 0 = off
  OP_M_SPEED = 0x30,     // u32 STEP Hz x10 (0 = stop)
  OP_M_ACCEL = 0x31,     // u32 Hz per second
  OP_M_CFG = 0x32,       // d1 nSLEEP(1 awake), d2 ENABLE(0 off,1 on,2 Hi-Z x8), d3 DIR, d4 STL_MODE(0..2), d5 stall report off(1)
  OP_M_CLEAR = 0x33,     // pulse nSLEEP to clear a driver fault
  OP_THERM = 0x40,       // u16 beta, u32 R0 (ohm)
  OP_RATE = 0x50,        // u16 telemetry period ms (0 = telemetry off, else 10..5000)
  OP_OTA_BEGIN = 0x60,   // u32 image size (bytes). Turns all outputs off, pauses telemetry, erases the spare app slot
  OP_OTA_END = 0x61,     // u32 CRC32 of the image: verify, switch boot slot, reboot. New image must hear from the host within 60 s or it rolls back
  OP_OTA_ABORT = 0x62,
  OP_OTA_INFO = 0x63,    // reply on ID_ACK: [0x63, 0, running slot, state (b0 pending-verify, b1 OTA in progress), u32 build id]
};
// ST_BUSY: USB is controlling the board (it spoke within USB_HOLD_MS); CAN control commands are refused,
// except OFF (always honoured) and PING (acked but does not extend the dead-man). Telemetry is sent on both links.
enum : uint8_t { ST_OK = 0, ST_BAD_ARG = 1, ST_UNKNOWN = 2, ST_REJECTED = 3, ST_BUSY = 4 };
static const uint32_t USB_HOLD_MS = 3000;

// ---- SYS flags (ID_SYS d4)
enum : uint8_t { SF_FUSE_PG = 1, SF_FUSE_FLT = 2, SF_INHIBIT = 4, SF_SOL = 8, SF_NFAULT_OK = 16, SF_STL_REP = 32, SF_DEADMAN_OK = 64,
                 SF_USB_ACTIVE = 128 };   // 1 = USB owns control (CAN commands get ST_BUSY), 0 = CAN may control
// ---- MOTOR flags (ID_MOTOR d6): b0 sleep, b1-2 enable mode, b3 dir, b4 stall-report-off, b5 nFAULT ok, b6 STL_REP

static const int16_t  INV16 = 0x7FFF;      // "no value" for signed 16-bit fields
static const uint16_t INVU16 = 0xFFFF;     // "no value" for unsigned 16-bit fields

inline void put16(uint8_t *d, uint16_t v) { d[0] = v & 0xFF; d[1] = v >> 8; }
inline void put32(uint8_t *d, uint32_t v) { d[0] = v; d[1] = v >> 8; d[2] = v >> 16; d[3] = v >> 24; }
inline uint16_t get16(const uint8_t *d) { return (uint16_t)d[0] | ((uint16_t)d[1] << 8); }
inline int16_t  geti16(const uint8_t *d) { return (int16_t)get16(d); }
inline uint32_t get32(const uint8_t *d) { return (uint32_t)d[0] | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24); }
}  // namespace nc
```
