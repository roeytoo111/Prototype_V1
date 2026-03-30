// =============================================================================
//  madgwick_filter.cpp — Madgwick AHRS 6-DOF implementation
//
//  The gradient-descent step fuses the accelerometer gravity reference with
//  gyroscope integration to correct drift over time.
// =============================================================================
#include "madgwick_filter.hpp"
#include <math.h>

void madgwickUpdate(MadgwickState &state,
                    float gx, float gy, float gz,
                    float ax, float ay, float az,
                    float dt)
{
  Quaternion &q = state.q;
  float beta = state.beta;

  // --- Normalize accelerometer (gravity reference) ---
  float aNorm = sqrtf(ax * ax + ay * ay + az * az);
  if (aNorm < 1e-6f) return;  // Skip on free-fall / invalid data
  float recipNorm = 1.0f / aNorm;
  ax *= recipNorm;
  ay *= recipNorm;
  az *= recipNorm;

  // --- Pre-computed terms for the gradient ---
  float _2qw = 2.0f * q.w;
  float _2qx = 2.0f * q.x;
  float _2qy = 2.0f * q.y;
  float _2qz = 2.0f * q.z;
  float _4qw = 4.0f * q.w;
  float _4qx = 4.0f * q.x;
  float _4qy = 4.0f * q.y;
  float _8qx = 8.0f * q.x;
  float _8qy = 8.0f * q.y;
  float qwqw = q.w * q.w;
  float qxqx = q.x * q.x;
  float qyqy = q.y * q.y;
  float qzqz = q.z * q.z;

  // Gradient of the objective function (accelerometer error surface)
  float s0 = _4qw * qyqy + _2qy * ax + _4qw * qxqx - _2qx * ay;
  float s1 = _4qx * qzqz - _2qz * ax + 4.0f * qwqw * q.x
           - _2qw * ay - _4qx + _8qx * qxqx + _8qx * qyqy + _4qx * az;
  float s2 = 4.0f * qwqw * q.y + _2qw * ax + _4qy * qzqz
           - _2qz * ay - _4qy + _8qy * qxqx + _8qy * qyqy + _4qy * az;
  float s3 = 4.0f * qxqx * q.z - _2qx * ax + 4.0f * qyqy * q.z - _2qy * ay;

  // Normalize gradient step
  float sNorm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
  if (sNorm < 1e-8f) return;
  recipNorm = 1.0f / sNorm;
  s0 *= recipNorm;
  s1 *= recipNorm;
  s2 *= recipNorm;
  s3 *= recipNorm;

  // --- Quaternion rate from gyroscope (kinematic equation) ---
  float qDot0 = 0.5f * (-q.x * gx - q.y * gy - q.z * gz);
  float qDot1 = 0.5f * ( q.w * gx + q.y * gz - q.z * gy);
  float qDot2 = 0.5f * ( q.w * gy - q.x * gz + q.z * gx);
  float qDot3 = 0.5f * ( q.w * gz + q.x * gy - q.y * gx);

  // --- Apply gradient-descent correction ---
  qDot0 -= beta * s0;
  qDot1 -= beta * s1;
  qDot2 -= beta * s2;
  qDot3 -= beta * s3;

  // --- Integrate to advance quaternion ---
  q.w += qDot0 * dt;
  q.x += qDot1 * dt;
  q.y += qDot2 * dt;
  q.z += qDot3 * dt;

  // --- Re-normalize (stay on the unit sphere) ---
  q = quatNormalize(q);
}
