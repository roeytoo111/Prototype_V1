// =============================================================================
//  quaternion.cpp — Quaternion math implementations
// =============================================================================
#include "quaternion.hpp"
#include <math.h>

Quaternion quatMultiply(Quaternion a, Quaternion b) {
  Quaternion r;
  r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  return r;
}

Quaternion quatConjugate(Quaternion q) {
  return { q.w, -q.x, -q.y, -q.z };
}

Quaternion quatNormalize(Quaternion q) {
  float norm = sqrtf(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
  if (norm < 1e-8f) return { 1.0f, 0.0f, 0.0f, 0.0f };
  float inv = 1.0f / norm;
  return { q.w * inv, q.x * inv, q.y * inv, q.z * inv };
}
