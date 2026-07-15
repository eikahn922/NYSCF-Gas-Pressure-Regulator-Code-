# NYSCF Gas Pressure Regulator Code

Arduino control code for a prototype gas pressure controller based on the NYSCF poster requirements:

- Maintain approximately 5% CO2 and 5% O2 in a gas stream.
- Read CO2 with an Adafruit SCD-41 / SCD4x sensor over I2C.
- Read O2 through an Alphasense O2-A3 analog amplifier circuit.
- Read pressure through a configurable analog pressure sensor input.
- Drive CO2, O2, and N2 proportional valves with PWM outputs through the required filter/amplifier hardware.

## Hardware Assumptions

| Function | Part / interface | Arduino connection |
| --- | --- | --- |
| CO2 sensing | Adafruit SCD-41 / SCD4x | I2C SDA/SCL |
| O2 sensing | Alphasense O2-A3 + amplifier | `A0` |
| Pressure feedback | Analog pressure sensor or valve feedback | `A1` |
| CO2 valve | Festo PPCV through PWM-to-voltage driver | `D3` PWM |
| O2 valve | Festo PPCV through PWM-to-voltage driver | `D5` PWM |
| N2 valve | Festo PPCV through PWM-to-voltage driver | `D6` PWM |

The poster labels outputs as D0, D1, and D2, but this code uses PWM-capable pins `D3`, `D5`, and `D6` because Arduino Uno pins `D0` and `D1` are used for serial communication.

## Required Arduino Library

Install this library in the Arduino IDE:

- `Adafruit SCD4x`

It will pull in the needed Adafruit sensor dependencies.

## Calibration Points To Update

Before running closed-loop control, edit the constants in `nyscf_gas_pressure_regulator/nyscf_gas_pressure_regulator.ino`:

- `Calibration::O2_ZERO_VOLTS`
- `Calibration::O2_AIR_VOLTS`
- `Calibration::PRESSURE_MIN_VOLTS`
- `Calibration::PRESSURE_MAX_VOLTS`
- `Calibration::PRESSURE_MIN_PSIG`
- `Calibration::PRESSURE_MAX_PSIG`
- `Targets::PRESSURE_PSIG`
- `Targets::MAX_SAFE_PRESSURE_PSIG`

The poster does not identify the exact pressure sensor, so the default assumes a common 0.5-4.5 V, 0-15 psig sensor.

## Control Behavior

The sketch runs two simple loops:

1. A pressure PID loop sets the total valve demand.
2. CO2 and O2 trim loops split that demand across CO2, O2, and balance N2.

If pressure is too high, a sensor is missing, or sensor data becomes stale, all valve PWM outputs go to zero.

## Serial Output

Open the Serial Monitor at `115200` baud. The sketch prints CSV rows:

```text
ms,pressure_psig,co2_percent,o2_percent,temp_c,humidity_percent,co2_valve,o2_valve,n2_valve,status
```

Valve values are normalized from `0.0` to `1.0`, where `1.0` corresponds to 100% PWM into the external valve-driver circuit.

## Safety Notes

This is prototype control code recreated from a poster-level product list. It is not validated life-safety or lab-safety software.

Use normally-closed valves, external pressure regulation, a mechanical relief valve, independent gas monitoring, and bench testing before connecting this to any real incubator, biological system, or pressurized gas source.
