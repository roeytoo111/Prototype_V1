// =============================================================================
//  posture_monitor.hpp — Calibration & deviation calculation
//
//  Builds on top of quaternion math and imu_manager to provide
//  high-level posture analysis functions.
// =============================================================================
#pragma once

#include "quaternion.hpp"

// Calibrated "good posture" baseline (set by calibrate())
extern Quaternion Q_baseline;

// Collect CALIBRATION_SAMPLES relative-quaternion readings from both IMUs,
// average them, normalize, and store the result in Q_baseline.
// Blocks until all samples are collected (keeps the Madgwick filter running).
void calibrate();

// Compute the current spine-bend deviation from Q_baseline (degrees).
//   1. Q_current_rel = conj(Q_lower) × Q_upper
//   2. Delta_Q       = conj(Q_baseline) × Q_current_rel
//   3. angle         = 2·acos(|Delta_Q.w|)  →  degrees
float calculateDeviation();
