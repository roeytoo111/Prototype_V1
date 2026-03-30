// =============================================================================
//  posture_monitor.cpp — Calibration & deviation implementation
// =============================================================================
#include <Arduino.h>
#include <math.h>
#include "posture_monitor.hpp"
#include "config.hpp"
#include "quaternion.hpp"
#include "imu_manager.hpp"

// -----------------------------------------
//  Calibrated baseline (identity until calibrate() is called)
// -----------------------------------------
Quaternion Q_baseline = { 1.0f, 0.0f, 0.0f, 0.0f };

// =============================================================================
//  calibrate()
//
//  Collects CALIBRATION_SAMPLES relative-quaternion snapshots while the
//  user holds a "good posture" position.  Averaging uses component-wise
//  summation followed by normalization; hemisphere flipping prevents
//  sign-ambiguity cancellation (q and –q represent the same rotation).
// =============================================================================
void calibrate() {
  Quaternion sumQ = { 0.0f, 0.0f, 0.0f, 0.0f };
  int samplesCollected = 0;

  while (samplesCollected < CALIBRATION_SAMPLES) {
    bool gotUpper = false;
    bool gotLower = false;

    // Wait until BOTH sensors deliver at least one new reading
    while (!gotUpper || !gotLower) {
      if (upperDataReady) {
        upperDataReady = false;
        readAndUpdateIMU(mpuUpper, madgwickUpper);
        gotUpper = true;
      }
      if (lowerDataReady) {
        lowerDataReady = false;
        readAndUpdateIMU(mpuLower, madgwickLower);
        gotLower = true;
      }
    }

    Quaternion Q_rel = quatMultiply(quatConjugate(madgwickLower.q),
                                    madgwickUpper.q);

    // Keep all samples in the same hemisphere so the average doesn't cancel
    if (samplesCollected > 0) {
      float dot = sumQ.w * Q_rel.w + sumQ.x * Q_rel.x
                + sumQ.y * Q_rel.y + sumQ.z * Q_rel.z;
      if (dot < 0.0f) {
        Q_rel.w = -Q_rel.w;
        Q_rel.x = -Q_rel.x;
        Q_rel.y = -Q_rel.y;
        Q_rel.z = -Q_rel.z;
      }
    }

    sumQ.w += Q_rel.w;
    sumQ.x += Q_rel.x;
    sumQ.y += Q_rel.y;
    sumQ.z += Q_rel.z;

    samplesCollected++;
  }

  // Divide by N then normalize → averaged unit quaternion
  float invN = 1.0f / (float)CALIBRATION_SAMPLES;
  sumQ.w *= invN;
  sumQ.x *= invN;
  sumQ.y *= invN;
  sumQ.z *= invN;
  Q_baseline = quatNormalize(sumQ);
}

// =============================================================================
//  calculateDeviation()
//
//  Q_current_rel captures the current relative orientation between upper
//  and lower IMU.  Delta_Q measures how far that is from the calibrated
//  baseline.  The scalar part of a unit quaternion encodes half the rotation
//  angle, so 2·acos(|w|) gives the full angle.  Using |w| removes the
//  q / –q sign ambiguity.
// =============================================================================
float calculateDeviation() {
  Quaternion Q_current_rel = quatMultiply(quatConjugate(madgwickLower.q),
                                          madgwickUpper.q);

  Quaternion Delta_Q = quatMultiply(quatConjugate(Q_baseline), Q_current_rel);

  float w_abs = fabsf(Delta_Q.w);
  if (w_abs > 1.0f) w_abs = 1.0f;  // Clamp before acos to avoid NaN

  return 2.0f * acosf(w_abs) * (180.0f / PI);
}
