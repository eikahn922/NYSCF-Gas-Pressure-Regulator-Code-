/*
  Firmware for the prototype described in “Digitizing the NYSCF Array Gas
  Pressure Controllers.” Valve safety belongs in hardware: use normally closed
  valves, a mechanical relief valve, and an independent gas monitor.
*/

#include <Arduino.h>
#include <SensirionI2cScd4x.h>
#include <Wire.h>
#include <math.h>

SensirionI2cScd4x scd4x;

namespace Pins {
  constexpr uint8_t O2_SENSOR = A0;
  constexpr uint8_t PRESSURE_SENSOR = A1;

  // The poster calls these outputs D0–D2. On an Uno, D0 and D1 belong to Serial.
  constexpr uint8_t CO2_VALVE_PWM = 3;
  constexpr uint8_t O2_VALVE_PWM = 5;
  constexpr uint8_t N2_VALVE_PWM = 6;
  constexpr uint8_t STATUS_LED = 13;
}

namespace Calibration {
  constexpr float ADC_REF_VOLTS = 5.0f;
  constexpr float ADC_MAX_COUNTS = 1023.0f;

  // Replace these two voltages with measurements from the assembled amplifier.
  constexpr float O2_ZERO_VOLTS = 0.00f;
  constexpr float O2_AIR_VOLTS = 4.18f;
  constexpr float O2_AIR_PERCENT = 20.90f;

  // The poster does not name a transducer; these defaults fit a 0.5–4.5 V unit.
  constexpr float PRESSURE_MIN_VOLTS = 0.50f;
  constexpr float PRESSURE_MAX_VOLTS = 4.50f;
  constexpr float PRESSURE_MIN_PSIG = 0.00f;
  constexpr float PRESSURE_MAX_PSIG = 15.00f;
}

namespace Targets {
  constexpr float PRESSURE_PSIG = 5.00f;
  constexpr float MAX_SAFE_PRESSURE_PSIG = 14.50f;
  constexpr float CO2_PERCENT = 5.00f;
  constexpr float O2_PERCENT = 5.00f;
}

namespace Control {
  constexpr unsigned long SAMPLE_PERIOD_MS = 250;
  constexpr unsigned long SENSOR_TIMEOUT_MS = 5000;

  constexpr float PRESSURE_KP = 0.13f;
  constexpr float PRESSURE_KI = 0.015f;
  constexpr float PRESSURE_KD = 0.030f;
  constexpr float PRESSURE_INTEGRAL_LIMIT = 20.0f;

  constexpr float CO2_KP = 0.030f;
  constexpr float CO2_KI = 0.0015f;
  constexpr float O2_KP = 0.030f;
  constexpr float O2_KI = 0.0015f;
  constexpr float GAS_INTEGRAL_LIMIT = 40.0f;

  constexpr float MIN_VALVE_DEMAND = 0.0f;
  constexpr float MAX_VALVE_DEMAND = 1.0f;
  constexpr float MAX_REACTIVE_GAS_FRACTION = 0.70f;
}

struct Readings {
  float pressurePsig;
  float co2Percent;
  float o2Percent;
  float temperatureC;
  float humidityPercent;
  bool pressureOk;
  bool co2Ok;
  bool o2Ok;
};

struct ValveCommand {
  float co2;
  float o2;
  float n2;
};

struct ControllerState {
  float pressureIntegral;
  float lastPressureError;
  float co2Integral;
  float o2Integral;
};

struct Scd41Sample {
  float co2Percent;
  float temperatureC;
  float humidityPercent;
  unsigned long capturedAtMs;
  bool valid;
};

bool scd41Ready = false;
unsigned long lastSampleMs = 0;

ControllerState controller = {0.0f, 0.0f, 0.0f, 0.0f};
Scd41Sample latestScd41 = {NAN, NAN, NAN, 0, false};

float clampFloat(float value, float minValue, float maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

float analogVoltage(uint8_t pin) {
  return analogRead(pin) * Calibration::ADC_REF_VOLTS / Calibration::ADC_MAX_COUNTS;
}

float mapFloat(float value, float inMin, float inMax, float outMin, float outMax) {
  if (fabs(inMax - inMin) < 0.0001f) {
    return outMin;
  }
  return outMin + (value - inMin) * (outMax - outMin) / (inMax - inMin);
}

float readPressurePsig(bool &ok) {
  const float volts = analogVoltage(Pins::PRESSURE_SENSOR);
  ok = volts >= 0.05f && volts <= (Calibration::ADC_REF_VOLTS + 0.05f);
  const float psig = mapFloat(
    volts,
    Calibration::PRESSURE_MIN_VOLTS,
    Calibration::PRESSURE_MAX_VOLTS,
    Calibration::PRESSURE_MIN_PSIG,
    Calibration::PRESSURE_MAX_PSIG
  );
  return clampFloat(psig, Calibration::PRESSURE_MIN_PSIG, Calibration::PRESSURE_MAX_PSIG);
}

float readO2Percent(bool &ok) {
  const float volts = analogVoltage(Pins::O2_SENSOR);
  ok = volts >= 0.0f && volts <= (Calibration::ADC_REF_VOLTS + 0.05f);
  const float percent = mapFloat(
    volts,
    Calibration::O2_ZERO_VOLTS,
    Calibration::O2_AIR_VOLTS,
    0.0f,
    Calibration::O2_AIR_PERCENT
  );
  return clampFloat(percent, 0.0f, 30.0f);
}

bool readCo2Percent(float &co2Percent, float &temperatureC, float &humidityPercent) {
  if (!scd41Ready) {
    return false;
  }

  bool dataReady = false;
  if (scd4x.getDataReadyStatus(dataReady) != 0) {
    return false;
  }

  if (dataReady) {
    uint16_t co2Ppm = 0;
    float newTemperatureC = 0.0f;
    float newHumidityPercent = 0.0f;

    if (scd4x.readMeasurement(co2Ppm, newTemperatureC, newHumidityPercent) != 0) {
      return false;
    }
    if (co2Ppm == 0) {
      return false;
    }

    latestScd41.co2Percent = co2Ppm / 10000.0f;
    latestScd41.temperatureC = newTemperatureC;
    latestScd41.humidityPercent = newHumidityPercent;
    latestScd41.capturedAtMs = millis();
    latestScd41.valid = true;
  }

  if (!latestScd41.valid) {
    return false;
  }

  co2Percent = latestScd41.co2Percent;
  temperatureC = latestScd41.temperatureC;
  humidityPercent = latestScd41.humidityPercent;
  return true;
}

Readings readSensors() {
  Readings readings = {};
  readings.pressurePsig = readPressurePsig(readings.pressureOk);
  readings.o2Percent = readO2Percent(readings.o2Ok);
  readings.co2Ok = readCo2Percent(
    readings.co2Percent,
    readings.temperatureC,
    readings.humidityPercent
  );

  if (!readings.co2Ok) {
    readings.co2Percent = NAN;
    readings.temperatureC = NAN;
    readings.humidityPercent = NAN;
  }

  return readings;
}

float computePressureDemand(float pressurePsig, float dtSeconds) {
  const float error = Targets::PRESSURE_PSIG - pressurePsig;
  controller.pressureIntegral += error * dtSeconds;
  controller.pressureIntegral = clampFloat(
    controller.pressureIntegral,
    -Control::PRESSURE_INTEGRAL_LIMIT,
    Control::PRESSURE_INTEGRAL_LIMIT
  );

  const float safeDtSeconds = dtSeconds < 0.001f ? 0.001f : dtSeconds;
  const float derivative = (error - controller.lastPressureError) / safeDtSeconds;
  controller.lastPressureError = error;

  const float demand =
    Control::PRESSURE_KP * error +
    Control::PRESSURE_KI * controller.pressureIntegral +
    Control::PRESSURE_KD * derivative;

  return clampFloat(demand, Control::MIN_VALVE_DEMAND, Control::MAX_VALVE_DEMAND);
}

ValveCommand computeValveCommand(
  const Readings &readings,
  float totalDemand,
  float dtSeconds
) {
  const float co2Error = Targets::CO2_PERCENT - readings.co2Percent;
  const float o2Error = Targets::O2_PERCENT - readings.o2Percent;

  controller.co2Integral += co2Error * dtSeconds;
  controller.o2Integral += o2Error * dtSeconds;
  controller.co2Integral = clampFloat(
    controller.co2Integral,
    -Control::GAS_INTEGRAL_LIMIT,
    Control::GAS_INTEGRAL_LIMIT
  );
  controller.o2Integral = clampFloat(
    controller.o2Integral,
    -Control::GAS_INTEGRAL_LIMIT,
    Control::GAS_INTEGRAL_LIMIT
  );

  float co2Fraction =
    Targets::CO2_PERCENT / 100.0f +
    Control::CO2_KP * co2Error +
    Control::CO2_KI * controller.co2Integral;

  float o2Fraction =
    Targets::O2_PERCENT / 100.0f +
    Control::O2_KP * o2Error +
    Control::O2_KI * controller.o2Integral;

  co2Fraction = clampFloat(co2Fraction, 0.0f, Control::MAX_REACTIVE_GAS_FRACTION);
  o2Fraction = clampFloat(o2Fraction, 0.0f, Control::MAX_REACTIVE_GAS_FRACTION);

  const float reactiveSum = co2Fraction + o2Fraction;
  if (reactiveSum > 0.95f) {
    co2Fraction *= 0.95f / reactiveSum;
    o2Fraction *= 0.95f / reactiveSum;
  }

  const float n2Fraction = clampFloat(1.0f - co2Fraction - o2Fraction, 0.0f, 1.0f);

  ValveCommand command;
  command.co2 = clampFloat(totalDemand * co2Fraction, 0.0f, 1.0f);
  command.o2 = clampFloat(totalDemand * o2Fraction, 0.0f, 1.0f);
  command.n2 = clampFloat(totalDemand * n2Fraction, 0.0f, 1.0f);
  return command;
}

void writeValve(uint8_t pin, float command) {
  command = clampFloat(command, 0.0f, 1.0f);
  analogWrite(pin, static_cast<int>(command * 255.0f + 0.5f));
}

void writeValves(const ValveCommand &command) {
  writeValve(Pins::CO2_VALVE_PWM, command.co2);
  writeValve(Pins::O2_VALVE_PWM, command.o2);
  writeValve(Pins::N2_VALVE_PWM, command.n2);
}

void closeValves() {
  const ValveCommand closed = {0.0f, 0.0f, 0.0f};
  writeValves(closed);
}

bool shouldFault(const Readings &readings) {
  if (!readings.pressureOk || !readings.co2Ok || !readings.o2Ok) {
    return true;
  }
  if (millis() - latestScd41.capturedAtMs > Control::SENSOR_TIMEOUT_MS) {
    return true;
  }
  if (readings.pressurePsig >= Targets::MAX_SAFE_PRESSURE_PSIG) {
    return true;
  }
  return false;
}

void clearIntegrators() {
  controller.pressureIntegral = 0.0f;
  controller.co2Integral = 0.0f;
  controller.o2Integral = 0.0f;
}

void printTelemetry(const Readings &readings, const ValveCommand &command, bool faulted) {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(readings.pressurePsig, 3);
  Serial.print(',');
  Serial.print(readings.co2Percent, 3);
  Serial.print(',');
  Serial.print(readings.o2Percent, 3);
  Serial.print(',');
  Serial.print(readings.temperatureC, 2);
  Serial.print(',');
  Serial.print(readings.humidityPercent, 2);
  Serial.print(',');
  Serial.print(command.co2, 3);
  Serial.print(',');
  Serial.print(command.o2, 3);
  Serial.print(',');
  Serial.print(command.n2, 3);
  Serial.print(',');
  Serial.println(faulted ? F("FAULT") : F("OK"));
}

void setup() {
  pinMode(Pins::CO2_VALVE_PWM, OUTPUT);
  pinMode(Pins::O2_VALVE_PWM, OUTPUT);
  pinMode(Pins::N2_VALVE_PWM, OUTPUT);
  pinMode(Pins::STATUS_LED, OUTPUT);
  closeValves();

  Serial.begin(115200);
  while (!Serial && millis() < 3000) {
    ;
  }

  Wire.begin();
  scd4x.begin(Wire, SCD41_I2C_ADDR_62);
  scd41Ready = scd4x.startPeriodicMeasurement() == 0;

  lastSampleMs = millis();

  Serial.println(
    F("ms,pressure_psig,co2_percent,o2_percent,temp_c,humidity_percent,co2_valve,o2_valve,n2_valve,status")
  );
  Serial.println(scd41Ready ? F("SCD41_OK") : F("SCD41_NOT_FOUND"));
}

void loop() {
  const unsigned long now = millis();
  if (now - lastSampleMs < Control::SAMPLE_PERIOD_MS) {
    return;
  }

  const float dtSeconds = (now - lastSampleMs) / 1000.0f;
  lastSampleMs = now;

  const Readings readings = readSensors();
  ValveCommand command = {0.0f, 0.0f, 0.0f};

  const bool faulted = shouldFault(readings);
  if (faulted) {
    closeValves();
    clearIntegrators();
    digitalWrite(Pins::STATUS_LED, (now / 250) % 2);
  } else {
    const float totalDemand = computePressureDemand(readings.pressurePsig, dtSeconds);
    command = computeValveCommand(readings, totalDemand, dtSeconds);
    writeValves(command);
    digitalWrite(Pins::STATUS_LED, HIGH);
  }

  printTelemetry(readings, command, faulted);
}
