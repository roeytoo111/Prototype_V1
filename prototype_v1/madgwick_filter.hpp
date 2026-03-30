// =============================================================================
//  madgwick_filter.hpp — Madgwick AHRS 6-DOF orientation filter
//
//  Reference: S. Madgwick, "An efficient orientation filter for inertial
//  and inertial/magnetic sensor arrays", 2010.
//
//  Each IMU gets its own MadgwickState so orientations are tracked
//  independently and output as separate quaternions.
// =============================================================================
#pragma once

#include "quaternion.hpp"

struct MadgwickState {
  Quaternion    q;             // Current orientation estimate
  float         beta;          // Filter gain (convergence vs. noise)
  unsigned long lastUpdateUs;  // Timestamp of last update (µs)
};

// Fuse gyroscope + accelerometer into an updated orientation quaternion.
// gx/gy/gz in rad/s, ax/ay/az in m/s², dt in seconds.
void madgwickUpdate(MadgwickState &state,
                    float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float dt);
