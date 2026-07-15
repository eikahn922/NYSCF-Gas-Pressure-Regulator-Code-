/*
  NYSCF Gas Pressure Regulator

  Poster-derived hardware assumptions:
  - Arduino-style microcontroller
  - Adafruit SCD-41 / SCD4x CO2 sensor on I2C
  - Alphasense O2-A3 oxygen sensor through an analog amplifier circuit
  - Analog pressure feedback into the Arduino
  - Festo proportional pressure control valves driven from filtered/amplified PWM

  This is a control starting point, not a certified gas safety system.
  Bench-test with inert gas, external regulators, normally-closed valves,
  and independent pressure relief before connecting to real equipment.
*/

#include <Adafruit_SCD4X.h>
#include <Wire.h>
#include <math.h>

Adafruit_SCD4X scd4x;

namespace Pins {
  const uint8_t O2_SENSOR = A0;
  const uint8_t PRESSURE_SENSOR = A1;

  // Use PWM-capable pins. Avoid D0/D1 on Arduino Uno because they are Serial RX/TX.
  const uint8_t CO2_VALVE_PWM = 3;
  const uint8_t O2_VALVE_PWM = 5;
  const uint8_t N2_VALVE_PWM = 6;
  const uint8_t STATUS_LED = 13;
}

namespace Calibration {
  const float ADC_REF_VOLTS = 5.0f;
  const float ADC_MAX_COUNTS = 1023.0f;

  // O2 sensor amplifier calibration.
  // Measure these on your actual circuit and update before closed-loop operation.
  const float O2_ZERO_VOLTS = 0.00f;       // output voltage in 0% O2
  const float O2_AIR_VOLTS = 4.18f;        // output voltage in room air after amplifier
  const float O2_AIR_PERCENT = 20.90f;

  // Pressure sensor calibration.
  // Poster does not name the pressure sensor, so this assumes a common 0.5-4.5V sensor.
  const float PRESSURE_MIN_VOLTS = 0.50f;
  const float PRESSURE_MAX_VOLTS = 4.50f;
  const float PRESSURE_MIN_PSIG = 0.00f;
  const float PRESSURE_MAX_PSIG = 15.00f;
}

namespace Targets {
  const float PRESSURE_PSIG = 5.00f;
  const float MAX_SAFE_PRESSURE_PSIG = 14.50f;
  const float CO2_PERCENT = 5.00f;
  const float O2_PERCENT = 5.00f;
}

namespace Control {
  const unsigned long SAMPLE_PERIOD_MS = 250;
  const unsigned long SENSOR_TIMEOUT_MS = 5000;

  // Pressure loop output is total valve demand from 0.0 to 1.0.
  const float PRESSURE_KP = 0.13f;
  const float PRESSURE_KI = 0.015f;
  const float PRESSURE_KD = 0.030f;
  const float PRESSURE_INTEGRAL_LIMIT = 20.0f;

  // Gas trim converts concentration error into valve mix adjustment.
  const float CO2_KP = 0.030f;
  const float CO2_KI = 0.0015f;
  const float O2_KP = 0.030f;
  const float O2_KI = 0.0015f;
  const float GAS_INTEGRAL_LIMIT = 40.0f;

  const float MIN_VALVE_DEMAND = 0.0f;
  const float MAX_VALVE_DEMAND = 1.0f;
  const float MAX_REACTIVE_GAS_FRACTION = 0.70f;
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

struct ValveDemand {
  float co2;
  float o2;
  float n2;
};

bool scd41Ready = false;
unsigned long lastSampleMs = 0;
unsigned long lastGoodSensorMs = 0;

float pressureIntegral = 0.0f;
float lastPressureError = 0.0f;
float co2Integral = 0.0f;
float o2Integral = 0.0f;

float clampFloat(float value, float minValue, float maxValue) {
  if (value < minValue) return minValue;
  if (value > maxValue) return maxValue;
  return value;
}

float analogVoltage(uint8_t pin) {
  return analogRead(pin) * Calibration::ADC_REF_VOLTS / Calibration::ADC_MAX_COUNTS;
}

float mapFloat(float value, float inMin, float inMax, float outMin, float outMax) {
  if (fabs(inMax - inMin) < 0.0001f) return outMin;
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
  if (!scd41Ready) return false;

  uint16_t co2Ppm = 0;
  sensors_event_t temperature;
  sensors_event_t humidity;

  if (!scd4x.getEvent(&co2Ppm, &temperature, &humidity)) {
    return false;
  }

  co2Percent = co2Ppm / 10000.0f;
  temperatureC = temperature.temperature;
  humidityPercent = humidity.relative_humidity;
  return true;
}

Readings readSensors() {
  Readings r;
  r.pressurePsig = readPressurePsig(r.pressureOk);
  r.o2Percent = readO2Percent(r.o2Ok);
  r.co2Ok = readCo2Percent(r.co2Percent, r.temperatureC, r.humidityPercent);

  if (!r.co2Ok) {
    r.co2Percent = NAN;
    r.temperatureC = NAN;
    r.humidityPercent = NAN;
  }

  if (r.pressureOk && r.co2Ok && r.o2Ok) {
    lastGoodSensorMs = millis();
  }

  return r;
}

float pressureLoop(float pressurePsig, float dtSeconds) {
  const float error = Targets::PRESSURE_PSIG - pressurePsig;
  pressureIntegral += error * dtSeconds;
  pressureIntegral = clampFloat(
    pressureIntegral,
    -Control::PRESSURE_INTEGRAL_LIMIT,
    Control::PRESSURE_INTEGRAL_LIMIT
  );

  const float safeDtSeconds = dtSeconds < 0.001f ? 0.001f : dtSeconds;
  const float derivative = (error - lastPressureError) / safeDtSeconds;
  lastPressureError = error;

  const float demand =
    Control::PRESSURE_KP * error +
    Control::PRESSURE_KI * pressureIntegral +
    Control::PRESSURE_KD * derivative;

  return clampFloat(demand, Control::MIN_VALVE_DEMAND, Control::MAX_VALVE_DEMAND);
}

ValveDemand concentrationLoop(const Readings &r, float totalDemand, float dtSeconds) {
  const float co2Error = Targets::CO2_PERCENT - r.co2Percent;
  const float o2Error = Targets::O2_PERCENT - r.o2Percent;

  co2Integral += co2Error * dtSeconds;
  o2Integral += o2Error * dtSeconds;
  co2Integral = clampFloat(co2Integral, -Control::GAS_INTEGRAL_LIMIT, Control::GAS_INTEGRAL_LIMIT);
  o2Integral = clampFloat(o2Integral, -Control::GAS_INTEGRAL_LIMIT, Control::GAS_INTEGRAL_LIMIT);

  float co2Fraction =
    Targets::CO2_PERCENT / 100.0f +
    Control::CO2_KP * co2Error +
    Control::CO2_KI * co2Integral;

  float o2Fraction =
    Targets::O2_PERCENT / 100.0f +
    Control::O2_KP * o2Error +
    Control::O2_KI * o2Integral;

  co2Fraction = clampFloat(co2Fraction, 0.0f, Control::MAX_REACTIVE_GAS_FRACTION);
  o2Fraction = clampFloat(o2Fraction, 0.0f, Control::MAX_REACTIVE_GAS_FRACTION);

  const float reactiveSum = co2Fraction + o2Fraction;
  if (reactiveSum > 0.95f) {
    co2Fraction *= 0.95f / reactiveSum;
    o2Fraction *= 0.95f / reactiveSum;
  }

  const float n2Fraction = clampFloat(1.0f - co2Fraction - o2Fraction, 0.0f, 1.0f);

  ValveDemand demand;
  demand.co2 = clampFloat(totalDemand * co2Fraction, 0.0f, 1.0f);
  demand.o2 = clampFloat(totalDemand * o2Fraction, 0.0f, 1.0f);
  demand.n2 = clampFloat(totalDemand * n2Fraction, 0.0f, 1.0f);
  return demand;
}

void writeValve(uint8_t pin, float demand) {
  demand = clampFloat(demand, 0.0f, 1.0f);
  analogWrite(pin, (int)(demand * 255.0f + 0.5f));
}

void writeValves(const ValveDemand &demand) {
  writeValve(Pins::CO2_VALVE_PWM, demand.co2);
  writeValve(Pins::O2_VALVE_PWM, demand.o2);
  writeValve(Pins::N2_VALVE_PWM, demand.n2);
}

void closeValves() {
  ValveDemand closed = {0.0f, 0.0f, 0.0f};
  writeValves(closed);
}

bool shouldFault(const Readings &r) {
  if (!r.pressureOk || !r.co2Ok || !r.o2Ok) return true;
  if (millis() - lastGoodSensorMs > Control::SENSOR_TIMEOUT_MS) return true;
  if (r.pressurePsig >= Targets::MAX_SAFE_PRESSURE_PSIG) return true;
  return false;
}

void printTelemetry(const Readings &r, const ValveDemand &demand, bool faulted) {
  Serial.print(millis());
  Serial.print(',');
  Serial.print(r.pressurePsig, 3);
  Serial.print(',');
  Serial.print(r.co2Percent, 3);
  Serial.print(',');
  Serial.print(r.o2Percent, 3);
  Serial.print(',');
  Serial.print(r.temperatureC, 2);
  Serial.print(',');
  Serial.print(r.humidityPercent, 2);
  Serial.print(',');
  Serial.print(demand.co2, 3);
  Serial.print(',');
  Serial.print(demand.o2, 3);
  Serial.print(',');
  Serial.print(demand.n2, 3);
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
    ; // Allow native USB boards to open Serial.
  }

  Wire.begin();
  scd41Ready = scd4x.begin();
  if (scd41Ready) {
    scd4x.startPeriodicMeasurement();
  }

  lastSampleMs = millis();
  lastGoodSensorMs = millis();

  Serial.println(F("ms,pressure_psig,co2_percent,o2_percent,temp_c,humidity_percent,co2_valve,o2_valve,n2_valve,status"));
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
  ValveDemand demand = {0.0f, 0.0f, 0.0f};

  const bool faulted = shouldFault(readings);
  if (faulted) {
    closeValves();
    pressureIntegral = 0.0f;
    co2Integral = 0.0f;
    o2Integral = 0.0f;
    digitalWrite(Pins::STATUS_LED, (now / 250) % 2);
  } else {
    const float totalDemand = pressureLoop(readings.pressurePsig, dtSeconds);
    demand = concentrationLoop(readings, totalDemand, dtSeconds);
    writeValves(demand);
    digitalWrite(Pins::STATUS_LED, HIGH);
  }

  printTelemetry(readings, demand, faulted);
}
