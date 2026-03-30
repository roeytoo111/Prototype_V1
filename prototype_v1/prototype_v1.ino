// =============================================================================
//  prototype_v1.ino — Posture Monitor FSM (thin shell)
//
//  All computation lives in the .hpp/.cpp modules:
//    config.hpp            → pins, thresholds, FSM enum
//    quaternion.hpp/.cpp   → quaternion math
//    madgwick_filter.hpp/.cpp → AHRS orientation filter
//    imu_manager.hpp/.cpp  → dual-MPU6050 driver & interrupt handling
//    posture_monitor.hpp/.cpp → calibration & deviation calculation
//
//  This file only contains setup(), loop(), and the FSM transitions.
// =============================================================================

#include <Wire.h>
#include "config.hpp"
#include "imu_manager.hpp"
#include "posture_monitor.hpp"

// -----------------------------------------
//  FSM state & logic variables
// -----------------------------------------
SystemState   currentState         = STATE_INIT;
unsigned long warningTimerStart    = 0;
float         currentDeviationAngle = 0.0f;

// =============================================================================
//  setup()
// =============================================================================
void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Serial.println("\n--- Starting Posture Monitor Prototype ---");

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(INT_UPPER,  INPUT);
  pinMode(INT_LOWER,  INPUT);

  Wire.begin(SDA_PIN, SCL_PIN);

  currentState = STATE_INIT;
}

// =============================================================================
//  loop() — Main FSM
// =============================================================================
void loop() {

  // Keep the Madgwick filter fed at full sensor rate, regardless of state
  processIMUInterrupts();

  switch (currentState) {

    // ==========================================
    // STATE 0: System Initialization
    // ==========================================
    case STATE_INIT:
      Serial.println("[STATE 0] Initializing Sensors...");

      if (!initSensors()) {
        delay(2000);
        break;  // Stay in Init until both sensors respond
      }

      Serial.println("[STATE 0] Sensors OK. Interrupts Attached. Hardware Ready.");
      currentState = STATE_CALIBRATION;
      break;

    // ==========================================
    // STATE 1: Smart Calibration
    // ==========================================
    case STATE_CALIBRATION:
      Serial.println("[STATE 1] Waiting for Calibration. Stand straight and press the button...");

      // Idle-wait: keep the Madgwick filter converging while user stands still
      while (digitalRead(BUTTON_PIN) == HIGH) {
        processIMUInterrupts();
        delay(1);  // Yield to RTOS / watchdog
      }

      Serial.println("[STATE 1] Button Pressed! Collecting 100 IMU Samples...");
      calibrate();

      Serial.print("[STATE 1] Calibration Complete. Q_baseline = (");
      Serial.print(Q_baseline.w, 4); Serial.print(", ");
      Serial.print(Q_baseline.x, 4); Serial.print(", ");
      Serial.print(Q_baseline.y, 4); Serial.print(", ");
      Serial.print(Q_baseline.z, 4); Serial.println(")");

      // Debounce: wait for button release
      while (digitalRead(BUTTON_PIN) == LOW) { delay(10); }

      currentState = STATE_GOOD_POSTURE;
      break;

    // ==========================================
    // STATE 2: Good Posture
    // ==========================================
    case STATE_GOOD_POSTURE:
      currentDeviationAngle = calculateDeviation();

      if (currentDeviationAngle > UPPER_LIMIT_DEG) {
        Serial.print("[STATE 2] Deviation ");
        Serial.print(currentDeviationAngle, 1);
        Serial.println(" deg > Upper Limit! Starting Debounce Timer.");
        warningTimerStart = millis();
        currentState = STATE_WARNING;
      }
      break;

    // ==========================================
    // STATE 3: Warning Phase
    // ==========================================
    case STATE_WARNING:
      currentDeviationAngle = calculateDeviation();

      if (currentDeviationAngle < LOWER_LIMIT_DEG) {
        Serial.println("[STATE 3] User corrected posture. Resetting Timer.");
        currentState = STATE_GOOD_POSTURE;
      }
      else if (millis() - warningTimerStart > DURATION_LIMIT_MS) {
        Serial.println("[STATE 3] Timer Limit Reached! Moving to VIOLATION.");
        currentState = STATE_VIOLATION;
      }
      break;

    // ==========================================
    // STATE 4: Posture Violation
    // ==========================================
    case STATE_VIOLATION:
      Serial.println("[STATE 4] FLAG EVENT: Violation Started! (Logging silent data)");

      while (currentDeviationAngle >= LOWER_LIMIT_DEG) {
        processIMUInterrupts();
        currentDeviationAngle = calculateDeviation();
      }

      Serial.println("[STATE 4] FLAG EVENT: Recovery. Back to Good Posture.");
      currentState = STATE_GOOD_POSTURE;
      break;
  }
}
