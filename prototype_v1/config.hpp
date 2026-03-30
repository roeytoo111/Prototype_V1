// =============================================================================
//  config.hpp — Central hardware & application configuration
//
//  All pin mappings, I2C addresses, FSM definitions, and tuning thresholds
//  live here so that every module shares a single source of truth.
// =============================================================================
#pragma once

#include <cstdint>

// -----------------------------------------
//  Hardware Pin Definitions (ESP32-S3)
// -----------------------------------------
constexpr uint8_t SDA_PIN    = 8;
constexpr uint8_t SCL_PIN    = 9;
constexpr uint8_t BUTTON_PIN = 6;
constexpr uint8_t INT_UPPER  = 4;
constexpr uint8_t INT_LOWER  = 5;

// -----------------------------------------
//  I2C Addresses (set by AD0 strap)
// -----------------------------------------
constexpr uint8_t MPU_UPPER_ADDR = 0x68;  // AD0 → GND
constexpr uint8_t MPU_LOWER_ADDR = 0x69;  // AD0 → 3.3 V

// -----------------------------------------
//  MPU6050 Register Addresses
//  (not exposed by the Adafruit library)
// -----------------------------------------
constexpr uint8_t MPU6050_REG_INT_PIN_CFG = 0x37;
constexpr uint8_t MPU6050_REG_INT_ENABLE  = 0x38;

// -----------------------------------------
//  Finite State Machine
// -----------------------------------------
enum SystemState {
  STATE_INIT,
  STATE_CALIBRATION,
  STATE_GOOD_POSTURE,
  STATE_WARNING,
  STATE_VIOLATION
};

// -----------------------------------------
//  Posture Thresholds & Timing
// -----------------------------------------
constexpr unsigned long DURATION_LIMIT_MS  = 10000;  // Warning-to-violation debounce
constexpr float         UPPER_LIMIT_DEG    = 15.0f;  // Deviation → enter warning
constexpr float         LOWER_LIMIT_DEG    = 12.0f;  // Deviation → recover to good

// -----------------------------------------
//  Calibration
// -----------------------------------------
constexpr int CALIBRATION_SAMPLES = 100;

// -----------------------------------------
//  Timing & debouncing (non-blocking FSM)
// -----------------------------------------
constexpr unsigned long INIT_RETRY_MS      = 2000;  // I2C re-probe interval if sensors missing
constexpr unsigned long BUTTON_DEBOUNCE_MS   = 50;   // Mechanical button settle time

// -----------------------------------------
//  Madgwick Filter Tuning
// -----------------------------------------
constexpr float MADGWICK_BETA = 0.1f;  // Convergence vs. noise trade-off
