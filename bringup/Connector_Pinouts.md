# Nebulizer Control Board V1 — connector pinouts

Source: `hardware/NebulizerV1.NET` (schematic netlist). "Goes to" uses the intended names from the name key in `Requirement_HW_SW.md` section 1.3. MCU pin / GPIO assignments for these nets are in `Requirement_HW_SW.md` section 3.

## J1 — USB-C
| Pin | Net |
|---|---|
| A4/B9, B4/A9 | `+USB_5V0` |
| A6, B6 | `USB_D_P` |
| A7, B7 | `USB_D_N` |
| A5, B5 | CC (`NetJ1_A5`, `NetJ1_B5`) |
| A1/B12, B1/A12, S1–S4 | GND |

## J2 — heater outputs (even pins and 7, 9, 11 are GND)
| Pin | Net | Goes to |
|---|---|---|
| 1 | `NOZZLE_HEATER` | Nozzle heater |
| 3 | `REG_HEATER` | Regulator heater |
| 5 | `EXTRA_HEATER4` | Air Heater 2 |
| 8 | `EXTRA_HEATER1` | Tank heater |
| 10 | `EXTRA_HEATER3` | Air Heater 1 |
| 12 | `EXTRA_HEATER2` | No heater fitted |

## J3 — thermistors (pins 2, 4, 6, 8, 10, 12, 13, 14 are GND)
| Pin | Net | Goes to |
|---|---|---|
| 1 | `REG_THERM` | Regulator thermistor |
| 3 | `NOZZLE_THERM` | Nozzle thermistor |
| 5 | `EXTRA_THERM1` | Tank thermistor 1 |
| 7 | `EXTRA_THERM2` | Tank thermistor 2 |
| 9 | `EXTRA_THERM3` | Air Heater 1 (no thermistor fitted yet) |
| 11 | `EXTRA_THERM4` | Air Heater 2 (no thermistor fitted yet) |

## J4 — solenoid
| Pin | Net |
|---|---|
| 1 | `+24V` |
| 2 | `SOL_GND` (switched low side, Q7) |

## J5 — stepper motor
| Pin | Net |
|---|---|
| 1 | `MOTOR_PIN1` |
| 2 | `MOTOR_PIN6` |
| 3 | `MOTOR_PIN3` |
| 4 | `MOTOR_PIN4` |
| 5, 6 | GND |

(Coil-to-pin assignment is not stated in the netlist.)

## J6 — SLF3S liquid flow sensor
| Pin | Net |
|---|---|
| 2 | `SDA-1` |
| 5 | `SCL-1` |
| 3 | `+3V3` |
| 1, 4, 7, 8 | GND |
| 6 | not connected in the netlist |

## J7 — drone connector
| Pin | Net |
|---|---|
| 1 | `CAN_H` |
| 5 | `CAN_L` |
| 4, 8 | `+VBAT` |
| 6 | `+5V0_DRONE` |
| 2, 3, 7 | GND |

## J8–J13 — small headers
| Connector | Pin 1 | Pin 2 |
|---|---|---|
| J8 | not listed in the netlist | GND |
| J9 | `SDA-0` | `SCL-0` |
| J10 | `+5V0_MUXO` | GND |
| J11 | `SDA-1` | `SCL-1` |
| J12 | `+3V3` | GND |
| J13 | `ADS_CH6` (via R28, e-fuse IMON) | `ADS_CH7` (via R62, e-fuse TEMP) |
