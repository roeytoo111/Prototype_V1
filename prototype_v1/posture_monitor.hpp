// =============================================================================
//  posture_monitor.hpp — Calibration & deviation calculation
//
//  Builds on quaternion math and imu_manager to provide high-level posture
//  analysis. Calibration is incremental (non-blocking) via calibrateReset()
//  and calibrateTick(); call processIMUInterrupts() in the main loop so DRDY
//  flags keep updating the Madgwick filters.
// =============================================================================
#pragma once

#include "quaternion.hpp"

// Calibrated "good posture" baseline (set when calibrateTick() finishes)
extern Quaternion Q_baseline;

// Reset incremental calibration state (call before collecting samples)
void calibrateReset();

// One non-blocking step: drains DRDY-driven updates via the main loop and
// records one averaged sample when both IMUs have produced a reading for this
// step. Returns true when CALIBRATION_SAMPLES have been collected and
// Q_baseline is written.
bool calibrateTick();

// Current spine-bend deviation from Q_baseline (degrees).
//   1. Q_current_rel = conj(Q_lower) × Q_upper
//   2. Delta_Q       = conj(Q_baseline) × Q_current_rel
//   3. angle         = 2·acos(|Delta_Q.w|)  →  degrees
float calculateDeviation();
