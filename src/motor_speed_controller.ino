// Closed-loop motor speed control - Teensy 4.0
// The pot (V/ADJ) sets a target speed. A PI controller drives the motor with PWM,
// using speed measured from the optical sensor. The LCD and Serial show the result.

#include <FreqMeasure.h>
#include <Wire.h>
#include "Waveshare_LCD1602.h"
#include "SN3193.h"

Waveshare_LCD1602 lcd(16, 2);  // 16x2 character I2C LCD
SN3193 sn3193;                 // RGB backlight controller for the LCD

// ===================== PINS =====================
const int POT_PIN       = A9;   // Pin 23: V/ADJ speed command (0 - 3.3 V)
const int MOTOR_PWM_PIN = 11;   // Pin 11: PWM signal to the motor-drive MOSFET
// The optical sensor input is Pin 22 (fixed by the FreqMeasure library)

// ===================== SETTINGS TO TUNE =====================
const int   PULSES_PER_REV = 1;     // Optical pulses per disc revolution (check by turning the disc by hand)
const float MAX_RPM        = 4000.0; // Top target speed: set to about 85% of the real top speed
const float MIN_RPM        = 100.0;  // Lowest target the motor can hold (speed reached at MIN_PWM)
const int   MIN_PWM        = 80;     // Lowest PWM while running (keeps the motor turning)
const int   START_PWM      = 1;     // PWM used to get the motor moving from rest (measure this)
const float DEADBAND_VOLTS = 0.04;   // Pot below this = motor off
const float ADC_MAX        = 4095.0; // 12-bit ADC full-scale count
const float RAMP_RPM_PER_S = MAX_RPM / 2.0;  // Setpoint rises at most this fast (smooth acceleration)

// ===================== PI CONTROLLER =====================
// Gains scale with the speed range, so changing MAX_RPM keeps the loop sensible.
// Kp = half of (PWM range per RPM of range); Ki = 2 x Kp (per second). Tune from here.
const float Kp = 0.5 * (255 - MIN_PWM) / MAX_RPM;   // PWM counts per RPM of error
const float Ki = 2.0 * Kp;                          // PWM counts per (RPM x second)
const float INTEGRAL_LIMIT = (255 - MIN_PWM) / Ki;  // Anti-windup: integral can use the full PWM range
float integralError = 0.0;

// ===================== STATE VARIABLES =====================
int   rawAdc          = 0;
float volts           = 0.0;   // Pot voltage (global so it can be printed)
double freqSum        = 0;
int   freqCount       = 0;
float measuredFreq    = 0.0;
float measuredRPM     = 0.0;   // Speed from the last two sensor periods
float filteredRPM     = 0.0;   // Smoothed speed used by the controller
float targetRPM       = 0.0;   // Speed requested by the pot
float rampedTargetRPM = 0.0;   // Target after the acceleration limiter
int   pwmDuty         = 0;

unsigned long lastPulseTime   = 0;
unsigned long lastControlTime = 0;
unsigned long lastSerialTime  = 0;
unsigned long lastLcdTime     = 0;

// ===================== SETUP =====================
void setup() {
  Serial.begin(9600);
  Serial.println("Closed-Loop Motor Control Initialising...");

  analogReadResolution(12);  // 12-bit ADC (about 0.8 mV per step at 3.3 V)

  // 20 kHz PWM is above hearing range, so the motor drive is silent
  pinMode(MOTOR_PWM_PIN, OUTPUT);
  analogWriteFrequency(MOTOR_PWM_PIN, 20000);
  analogWrite(MOTOR_PWM_PIN, 0);

  // LCD backlight controller
  if (!sn3193.begin()) {
    Serial.println("Warning: SN3193 backlight controller not detected.");
  } else {
    sn3193.powerOn();
    sn3193.mode(0);
    sn3193.setCurrent(4);
    sn3193.turnOn(1);
    sn3193.turnOn(2);
    sn3193.turnOn(3);
    sn3193.setPWM(1, 100);
    sn3193.setPWM(2, 100);
    sn3193.setPWM(3, 100);
    sn3193.pwmUpdate();
  }

  // LCD display
  lcd.init();
  lcd.setCursor(0, 0);
  lcd.send_string("Motor Controller");
  lcd.setCursor(0, 1);
  lcd.send_string("System Ready...");
  delay(800);

  FreqMeasure.begin();  // Hardware frequency capture on Pin 22

  // Start all timers together after the start-up delay
  unsigned long startMillis = millis();
  lastPulseTime   = startMillis;
  lastControlTime = startMillis;
  lastSerialTime  = startMillis;
  lastLcdTime     = startMillis;
}

// ===================== MAIN LOOP =====================
void loop() {
  unsigned long now = millis();

  // ---- 1) SPEED MEASUREMENT AND SOFTWARE FILTERING ----
  if (FreqMeasure.available()) {
    freqSum += FreqMeasure.read();
    freqCount++;
    lastPulseTime = now;

    // Filter stage 1: average 2 sensor periods to reduce pulse-to-pulse noise
    if (freqCount >= 2) {
      measuredFreq = FreqMeasure.countToFrequency(freqSum / freqCount);
      measuredRPM  = (measuredFreq / (float)PULSES_PER_REV) * 60.0;

      // Filter stage 2: reject impossible speeds (keep the previous value)
      if (measuredRPM > MAX_RPM * 1.2) {
        measuredRPM = filteredRPM;
      }

      // Filter stage 3: exponential moving average (low-pass), weight 0.3 on the new reading
      filteredRPM = (0.7 * filteredRPM) + (0.3 * measuredRPM);
      filteredRPM = constrain(filteredRPM, 0.0, MAX_RPM * 1.2);

      freqSum   = 0;
      freqCount = 0;
    }
  }

  // No sensor pulse for 500 ms means the disc has stopped
  if (now - lastPulseTime > 500) {
    measuredFreq = 0.0;
    measuredRPM  = 0.0;
    filteredRPM  = 0.0;
    freqSum      = 0;
    freqCount    = 0;
  }

  // ---- 2) SPEED CONTROL (50 Hz, every 20 ms) ----
  if (now - lastControlTime >= 20) {
    float dt = (now - lastControlTime) / 1000.0;
    lastControlTime = now;

    // Read the pot and turn it into a target speed
    rawAdc = analogRead(POT_PIN);
    volts  = (rawAdc * 3.3) / ADC_MAX;

    if (volts < DEADBAND_VOLTS) {
      targetRPM = 0.0;
    } else {
      float scaled = (volts - DEADBAND_VOLTS) / (3.3 - DEADBAND_VOLTS);
      targetRPM = constrain(scaled * MAX_RPM, MIN_RPM, MAX_RPM);
    }

    // Acceleration limiter: the setpoint rises and falls smoothly, not in steps
    float maxStep = RAMP_RPM_PER_S * dt;
    if (rampedTargetRPM < targetRPM) {
      rampedTargetRPM = min(rampedTargetRPM + maxStep, targetRPM);
    } else if (rampedTargetRPM > targetRPM) {
      rampedTargetRPM = max(rampedTargetRPM - maxStep, targetRPM);
    }

    if (rampedTargetRPM <= 0.0) {
      // Pot at zero: motor off
      pwmDuty = 0;
      integralError = 0.0;
    } else if (filteredRPM <= 0.0) {
      // Target requested but no speed reading yet: give the motor a firm push to start.
      // The integral is pre-loaded so the PI takes over at the same PWM (no sudden drop).
      pwmDuty = START_PWM;
      integralError = (START_PWM - MIN_PWM) / Ki;
    } else {
      // PI feedback: compare target with measured speed
      float error = rampedTargetRPM - filteredRPM;
      integralError += error * dt;
      integralError = constrain(integralError, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

      float controlEffort = MIN_PWM + (Kp * error) + (Ki * integralError);
      pwmDuty = constrain((int)controlEffort, MIN_PWM, 255);
    }

    analogWrite(MOTOR_PWM_PIN, pwmDuty);
  }

  // ---- 3) LCD FEEDBACK (every 200 ms; I2C writes are slow) ----
  if (now - lastLcdTime >= 200) {
    lastLcdTime = now;

    char line1[17];
    char line2[17];
    snprintf(line1, sizeof(line1), "Set:%4.0f RPM    ", rampedTargetRPM);
    snprintf(line2, sizeof(line2), "Act:%4.0f PWM:%3d", filteredRPM, pwmDuty);

    lcd.setCursor(0, 0);
    lcd.send_string(line1);
    lcd.setCursor(0, 1);
    lcd.send_string(line2);
  }

  // ---- 4) SERIAL MONITOR / PLOTTER OUTPUT (every 50 ms) ----
  if (now - lastSerialTime >= 50) {
    lastSerialTime = now;

    Serial.print("Volts:");
    Serial.print(volts, 2);
    Serial.print(",Set_RPM:");
    Serial.print(rampedTargetRPM, 0);
    Serial.print(",Act_RPM:");
    Serial.print(filteredRPM, 0);
    Serial.print(",PWM:");
    Serial.println(pwmDuty);
  }
}
