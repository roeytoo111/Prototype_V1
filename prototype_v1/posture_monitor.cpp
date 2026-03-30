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
//  Calibrated baseline (identity until calibration completes)
// -----------------------------------------
Quaternion Q_baseline = { 1.0f, 0.0f, 0.0f, 0.0f };

namespace {

struct CalibProgress {
  int        samplesCollected = 0;
  Quaternion sumQ             = { 0.0f, 0.0f, 0.0f, 0.0f };
  bool       gotUpper         = false;
  bool       gotLower         = false;
};

CalibProgress g_calib;

}  // namespace

// =============================================================================
void calibrateReset() {
  g_calib = CalibProgress{};
}

// =============================================================================
// Paired samples: accumulate one Q_rel only after both IMUs have had a DRDY
// read in this step (possibly split across loop iterations). Caller must not
// invoke processIMUInterrupts() before this in the same loop iteration.
// =============================================================================
bool calibrateTick() {
  if (g_calib.samplesCollected >= CALIBRATION_SAMPLES) {
    return true;
  }

  if (!g_calib.gotUpper && upperDataReady) {
    upperDataReady = false;
    readAndUpdateIMU(mpuUpper, madgwickUpper);
    g_calib.gotUpper = true;
  }
  if (!g_calib.gotLower && lowerDataReady) {
    lowerDataReady = false;
    readAndUpdateIMU(mpuLower, madgwickLower);
    g_calib.gotLower = true;
  }

  if (!g_calib.gotUpper || !g_calib.gotLower) {
    return false;
  }

  Quaternion Q_rel = quatMultiply(quatConjugate(madgwickLower.q), madgwickUpper.q);

  if (g_calib.samplesCollected > 0) {
    float dot = g_calib.sumQ.w * Q_rel.w + g_calib.sumQ.x * Q_rel.x
              + g_calib.sumQ.y * Q_rel.y + g_calib.sumQ.z * Q_rel.z;
    if (dot < 0.0f) {
      Q_rel.w = -Q_rel.w;
      Q_rel.x = -Q_rel.x;
      Q_rel.y = -Q_rel.y;
      Q_rel.z = -Q_rel.z;
    }
  }

  g_calib.sumQ.w += Q_rel.w;
  g_calib.sumQ.x += Q_rel.x;
  g_calib.sumQ.y += Q_rel.y;
  g_calib.sumQ.z += Q_rel.z;

  g_calib.samplesCollected++;
  g_calib.gotUpper = false;
  g_calib.gotLower = false;

  if (g_calib.samplesCollected < CALIBRATION_SAMPLES) {
    return false;
  }

  float invN = 1.0f / static_cast<float>(CALIBRATION_SAMPLES);
  g_calib.sumQ.w *= invN;
  g_calib.sumQ.x *= invN;
  g_calib.sumQ.y *= invN;
  g_calib.sumQ.z *= invN;
  Q_baseline = quatNormalize(g_calib.sumQ);
  return true;
}

// =============================================================================
float calculateDeviation() {
  Quaternion Q_current_rel = quatMultiply(quatConjugate(madgwickLower.q), madgwickUpper.q);

  Quaternion Delta_Q = quatMultiply(quatConjugate(Q_baseline), Q_current_rel);

  float w_abs = fabsf(Delta_Q.w);
  if (w_abs > 1.0f) w_abs = 1.0f;

  return 2.0f * acosf(w_abs) * (180.0f / PI);
}
