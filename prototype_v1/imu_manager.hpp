// =============================================================================
//  imu_manager.hpp — Dual-MPU6050 hardware abstraction
//
//  Owns the sensor objects, Madgwick filter states, and interrupt flags.
//  Exposes a simple API: init → process → query quaternions.
// =============================================================================
#pragma once

#include <Adafruit_MPU6050.h>
#include "madgwick_filter.hpp"
#include "quaternion.hpp"

// Sensor objects (defined in imu_manager.cpp)
extern Adafruit_MPU6050 mpuUpper;
extern Adafruit_MPU6050 mpuLower;

// Per-sensor Madgwick filter states
extern MadgwickState madgwickUpper;
extern MadgwickState madgwickLower;

// Interrupt flags set by ISRs, consumed by processIMUInterrupts()
extern volatile bool upperDataReady;
extern volatile bool lowerDataReady;

// Initialize both MPU6050 sensors, configure ranges & DLPF,
// enable DRDY interrupts, and attach ISRs.
// Returns true if both sensors were found on the bus.
bool initSensors();

// Read one sensor and feed its data into the corresponding Madgwick filter.
// Only call when the matching DRDY flag is set.
void readAndUpdateIMU(Adafruit_MPU6050 &mpu, MadgwickState &state);

// Drain both DRDY flags — keeps the filter current inside any busy-wait loop.
void processIMUInterrupts();
