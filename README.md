# NYSCF gas controller firmware

Arduino firmware for the bench prototype described in “Digitizing the NYSCF Array Gas Pressure Controllers.” The sketch samples pressure, CO2, and O2; computes commands for three proportional valves; and closes every valve when its sensor checks fail.

> This is prototype firmware, not a certified gas-safety system. Keep pressure relief, source regulation, and gas monitoring independent of the Arduino.

## Signal path

| Signal | Hardware | Arduino connection |
| --- | --- | --- |
| CO2, temperature, humidity | Adafruit SCD-41 / SCD4x | I2C SDA/SCL |
| O2 | Alphasense O2-A3 with analog amplifier | `A0` |
| Pressure | Analog pressure transducer | `A1` |
| CO2 valve command | Festo PPCV with PWM-to-voltage driver | `D3` PWM |
| O2 valve command | Festo PPCV with PWM-to-voltage driver | `D5` PWM |
| N2 valve command | Festo PPCV with PWM-to-voltage driver | `D6` PWM |

The poster labels the valve outputs D0–D2. The sketch uses D3, D5, and D6 because those pins support PWM on an Arduino Uno and leave D0/D1 available for serial communication. The Arduino must drive each valve through the appropriate filter/amplifier stage, never from an I/O pin directly.

## Before the first bench run

Install `Sensirion I2C SCD4x` from the Arduino Library Manager. Install its `Sensirion Core` dependency when prompted.

Then measure the assembled sensor circuits and update these constants in [`nyscf_gas_pressure_regulator.ino`](nyscf_gas_pressure_regulator/nyscf_gas_pressure_regulator.ino):

- `Calibration::O2_ZERO_VOLTS`
- `Calibration::O2_AIR_VOLTS`
- `Calibration::PRESSURE_MIN_VOLTS`
- `Calibration::PRESSURE_MAX_VOLTS`
- `Calibration::PRESSURE_MIN_PSIG`
- `Calibration::PRESSURE_MAX_PSIG`
- `Targets::PRESSURE_PSIG`
- `Targets::MAX_SAFE_PRESSURE_PSIG`

The source poster does not identify a pressure transducer. The checked-in defaults assume a 0.5–4.5 V, 0–15 psig part; treat them as placeholders until the installed transducer has been verified.

## What runs every 250 ms

1. Read the pressure and oxygen analog inputs and request the latest SCD-41 sample.
2. Use a PID loop to convert pressure error into total valve demand from `0.0` to `1.0`.
3. Use separate PI trims for CO2 and O2; assign the remaining demand to N2.
4. Write the three normalized commands as 8-bit PWM.
5. Close all valves if a sensor fails, data is stale for 5 s, or pressure reaches 14.5 psig.

The status LED stays on during normal control and flashes at 2 Hz while faulted. Controller integrators are cleared during a fault so the valves do not reopen with accumulated error.

## Serial telemetry

Open the Serial Monitor at 115200 baud. The sketch writes this CSV header:

```text
ms,pressure_psig,co2_percent,o2_percent,temp_c,humidity_percent,co2_valve,o2_valve,n2_valve,status
```

Valve columns are normalized from `0.0` to `1.0`. `status` is `OK` or `FAULT`. At startup, one additional line reports `SCD41_OK` or `SCD41_NOT_FOUND`.

## Bench safeguards

- Use normally closed valves.
- Fit a mechanical relief valve below the weakest component’s pressure rating.
- Regulate each gas source independently of this controller.
- Verify O2 and CO2 with a second instrument during calibration.
- Start with inert gas and disconnected process equipment.

The poster transcription and the assumptions derived from it are recorded in [`docs/poster-derived-requirements.md`](docs/poster-derived-requirements.md).
