# Poster-Derived Requirements

Source: NYSCF poster titled "Digitizing the NYSCF array Gas Pressure Controllers."

## Objectives Captured

- Select a microcontroller for the gas pressure controller.
- Construct a gas flow tube with constant CO2 and O2 sensing.
- Use the microcontroller to control rates of gas pressure controllers attached to N2, O2, and CO2.
- Maintain approximately 5% O2 and 5% CO2.
- Digitally monitor CO2 and O2.

## Hardware Captured

- Arduino microcontroller.
- I2C communication.
- Analog voltage input.
- PWM output used to emulate analog output.
- Adafruit SCD-41 / SCD4x CO2 sensor.
- Alphasense O2-A3 oxygen sensor.
- Festo proportional pressure control valve.
- Pressure range noted on poster: 0-15 psig / 720 lph.

## Important Implementation Notes

- The exact pressure sensor model is not named on the poster.
- The O2 analog circuit requires real calibration against known gas concentrations.
- The Festo valve likely requires a voltage/current driver stage. Arduino PWM must not be wired directly unless the external driver converts it to the required control signal.
- This code maps the poster's logical digital outputs to Arduino PWM pins `D3`, `D5`, and `D6`.
