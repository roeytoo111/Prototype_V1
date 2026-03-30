// =============================================================================
//  app_fsm.cpp - Non-blocking FSM implementation
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "app_fsm.hpp"
#include "config.hpp"
#include "imu_manager.hpp"
#include "posture_monitor.hpp"

namespace {

enum class CalibSub : uint8_t {
  WaitButton,
  Collecting,
  WaitRelease
};

SystemState     g_state           = STATE_INIT;
CalibSub        g_calibSub        = CalibSub::WaitButton;
unsigned long   g_warningStartMs  = 0;
float           g_deviationDeg    = 0.0f;

unsigned long   g_nextInitAttemptMs = 0;

SystemState     g_prevState       = static_cast<SystemState>(255);

// Stable LOW (pressed) for BUTTON_DEBOUNCE_MS
bool buttonPressedStable() {
  static unsigned long lowSince = 0;
  if (digitalRead(BUTTON_PIN) == HIGH) {
    lowSince = 0;
    return false;
  }
  if (lowSince == 0) lowSince = millis();
  return (millis() - lowSince >= BUTTON_DEBOUNCE_MS);
}

// Stable HIGH (released) for BUTTON_DEBOUNCE_MS
bool buttonReleasedStable() {
  static unsigned long highSince = 0;
  if (digitalRead(BUTTON_PIN) == LOW) {
    highSince = 0;
    return false;
  }
  if (highSince == 0) highSince = millis();
  return (millis() - highSince >= BUTTON_DEBOUNCE_MS);
}

void onStateEnter(SystemState s) {
  switch (s) {
    case STATE_INIT:
      Serial.println("[INIT] Probing MPU6050 sensors on I2C...");
      break;
    case STATE_CALIBRATION:
      Serial.println("[CAL] Stand straight in good posture, then press the button.");
      g_calibSub = CalibSub::WaitButton;
      break;
    case STATE_GOOD_POSTURE:
      Serial.println("[RUN] Monitoring posture.");
      break;
    case STATE_WARNING:
      Serial.println("[WARN] Deviation above limit - sustained-bad timer running.");
      break;
    case STATE_VIOLATION:
      Serial.println("[VIOLATION] Poor posture sustained - log / notify (placeholder).");
      break;
    default:
      break;
  }
}

}  // namespace

// =============================================================================
void postureAppSetup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("\n--- Wearable Posture Monitor (prototype) ---");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(INT_UPPER, INPUT);
  pinMode(INT_LOWER, INPUT);

  Wire.begin(SDA_PIN, SCL_PIN);

  g_state               = STATE_INIT;
  g_calibSub            = CalibSub::WaitButton;
  g_nextInitAttemptMs   = 0;
  g_prevState           = static_cast<SystemState>(255);
}

// =============================================================================
void postureAppLoop() {
  // While collecting calibration samples, calibrateTick() must read DRDY flags
  // and call readAndUpdateIMU() itself. If we ran processIMUInterrupts() here first,
  // flags would already be cleared and calibrateTick() would starve.
  const bool calibCollecting =
      (g_state == STATE_CALIBRATION && g_calibSub == CalibSub::Collecting);
  if (!calibCollecting) {
    processIMUInterrupts();
  }

  if (g_state != g_prevState) {
    onStateEnter(g_state);
    g_prevState = g_state;
  }

  switch (g_state) {

    case STATE_INIT: {
      if ((long)(millis() - g_nextInitAttemptMs) >= 0) {
        if (initSensors()) {
          Serial.println("[INIT] Sensors OK. DRDY interrupts attached.");
          g_state = STATE_CALIBRATION;
        } else {
          Serial.println("[INIT] Sensors not found - retrying...");
          g_nextInitAttemptMs = millis() + INIT_RETRY_MS;
        }
      }
      break;
    }

    case STATE_CALIBRATION: {
      switch (g_calibSub) {

        case CalibSub::WaitButton:
          if (buttonPressedStable()) {
            Serial.println("[CAL] Button OK. Collecting baseline samples...");
            calibrateReset();
            g_calibSub = CalibSub::Collecting;
          }
          break;

        case CalibSub::Collecting:
          if (calibrateTick()) {
            Serial.print("[CAL] Complete. Q_baseline = (");
            Serial.print(Q_baseline.w, 4); Serial.print(", ");
            Serial.print(Q_baseline.x, 4); Serial.print(", ");
            Serial.print(Q_baseline.y, 4); Serial.print(", ");
            Serial.print(Q_baseline.z, 4); Serial.println(")");
            Serial.println("[CAL] Release the button.");
            g_calibSub = CalibSub::WaitRelease;
          }
          break;

        case CalibSub::WaitRelease:
          if (buttonReleasedStable()) {
            g_state = STATE_GOOD_POSTURE;
          }
          break;
      }
      break;
    }

    case STATE_GOOD_POSTURE:
      g_deviationDeg = calculateDeviation();
      if (g_deviationDeg > UPPER_LIMIT_DEG) {
        Serial.print("[RUN] Deviation ");
        Serial.print(g_deviationDeg, 1);
        Serial.println(" deg - entering warning.");
        g_warningStartMs = millis();
        g_state = STATE_WARNING;
      }
      break;

    case STATE_WARNING:
      g_deviationDeg = calculateDeviation();
      if (g_deviationDeg < LOWER_LIMIT_DEG) {
        Serial.println("[WARN] Posture corrected - back to good.");
        g_state = STATE_GOOD_POSTURE;
      } else if (millis() - g_warningStartMs > DURATION_LIMIT_MS) {
        Serial.println("[WARN] Timer expired - violation.");
        g_state = STATE_VIOLATION;
      }
      break;

    case STATE_VIOLATION:
      g_deviationDeg = calculateDeviation();
      if (g_deviationDeg < LOWER_LIMIT_DEG) {
        Serial.println("[VIOLATION] Recovered - good posture.");
        g_state = STATE_GOOD_POSTURE;
      }
      break;
  }
}
