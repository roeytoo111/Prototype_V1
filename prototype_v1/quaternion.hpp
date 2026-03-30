// =============================================================================
//  quaternion.hpp — Quaternion type and pure-math helpers
//
//  No hardware dependencies — this module is portable and testable on any
//  platform that provides <math.h>.
// =============================================================================
#pragma once

struct Quaternion {
  float w, x, y, z;
};

// Hamilton product: combines two rotations into one
Quaternion quatMultiply(Quaternion a, Quaternion b);

// Conjugate = inverse for unit quaternions (negates the vector part)
Quaternion quatConjugate(Quaternion q);

// Normalize to unit length; returns identity if magnitude ≈ 0
Quaternion quatNormalize(Quaternion q);
