// =============================================================================
//  imu_manager.cpp — Dual-MPU6050 driver + interrupt handling
// =============================================================================
#include <Arduino.h>
#include <Wire.h>
#include "imu_manager.hpp"
#include "config.hpp"

// -----------------------------------------
//  Global sensor objects
// -----------------------------------------
Adafruit_MPU6050 mpuUpper;
Adafruit_MPU6050 mpuLower;

// -----------------------------------------
//  Per-sensor Madgwick states
// -----------------------------------------
MadgwickState madgwickUpper = { {1, 0, 0, 0}, MADGWICK_BETA, 0 };
MadgwickState madgwickLower = { {1, 0, 0, 0}, MADGWICK_BETA, 0 };

// -----------------------------------------
//  Interrupt flags (volatile — written in ISR, read in main context)
// -----------------------------------------
volatile bool upperDataReady = false;
volatile bool lowerDataReady = false;

// =============================================================================
//  ISR Handlers — set flag only; all I2C work happens in main context
// =============================================================================
static void IRAM_ATTR onUpperDataReady() { upperDataReady = true; }
static void IRAM_ATTR onLowerDataReady() { lowerDataReady = true; }

// =============================================================================
//  Enable MPU6050 Data-Ready interrupt (direct register write)
//
//  The Adafruit library doesn't expose DRDY config, so we poke the
//  INT_PIN_CFG and INT_ENABLE registers ourselves over I2C.
// =============================================================================
static void enableDataReadyInterrupt(uint8_t i2cAddr) {
  // INT_PIN_CFG: active-high, push-pull, 50 µs pulse, clear on any read
  Wire.beginTransmission(i2cAddr);
  Wire.write(MPU6050_REG_INT_PIN_CFG);
  Wire.write(0x00);
  Wire.endTransmission();

  // INT_ENABLE: bit 0 = DATA_RDY_EN
  Wire.beginTransmission(i2cAddr);
  Wire.write(MPU6050_REG_INT_ENABLE);
  Wire.write(0x01);
  Wire.endTransmission();
}

// =============================================================================
//  initSensors()
// =============================================================================
bool initSensors() {
  if (!mpuUpper.begin(MPU_UPPER_ADDR, &Wire)) {
    Serial.println("ERROR: Upper MPU6050 (0x68) NOT FOUND. Check wiring!");
    return false;
  }

  if (!mpuLower.begin(MPU_LOWER_ADDR, &Wire)) {
    Serial.println("ERROR: Lower MPU6050 (0x69) NOT FOUND. Check AD0 3.3V connection!");
    return false;
  }

  // Configure for human movement (low G, moderate rotation)
  mpuUpper.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpuUpper.setGyroRange(MPU6050_RANGE_500_DEG);
  mpuUpper.setFilterBandwidth(MPU6050_BAND_44_HZ);

  mpuLower.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpuLower.setGyroRange(MPU6050_RANGE_500_DEG);
  mpuLower.setFilterBandwidth(MPU6050_BAND_44_HZ);

  // Enable Data-Ready interrupts on both MPU6050 chips
  enableDataReadyInterrupt(MPU_UPPER_ADDR);
  enableDataReadyInterrupt(MPU_LOWER_ADDR);

  // Attach hardware ISRs (RISING edge matches active-high config)
  attachInterrupt(digitalPinToInterrupt(INT_UPPER), onUpperDataReady, RISING);
  attachInterrupt(digitalPinToInterrupt(INT_LOWER), onLowerDataReady, RISING);

  // Seed timestamps so the first dt is small, not since boot
  madgwickUpper.lastUpdateUs = micros();
  madgwickLower.lastUpdateUs = micros();

  return true;
}

// =============================================================================
//  readAndUpdateIMU()
//
//  Called only when DRDY interrupt has fired, guaranteeing fresh data and
//  a stable dt tied to the MPU6050 sample rate (~1 kHz with DLPF on).
// =============================================================================
void readAndUpdateIMU(Adafruit_MPU6050 &mpu, MadgwickState &state) {
  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  unsigned long nowUs = micros();
  float dt = (float)(nowUs - state.lastUpdateUs) / 1000000.0f;

  if (dt <= 0.0f || dt > 0.5f) dt = 0.001f;  // Guard first call / rollover
  state.lastUpdateUs = nowUs;

  // Adafruit library already gives gyro in rad/s and accel in m/s²
  madgwickUpdate(state,
                 gyro.gyro.x,          gyro.gyro.y,          gyro.gyro.z,
                 accel.acceleration.x,  accel.acceleration.y, accel.acceleration.z,
                 dt);
}

// =============================================================================
//  processIMUInterrupts()
//
//  Drain both flags so the Madgwick filter stays current inside any
//  blocking while-loop (calibration wait, violation lock, etc.).
// =============================================================================
void processIMUInterrupts() {
  if (upperDataReady) {
    upperDataReady = false;
    readAndUpdateIMU(mpuUpper, madgwickUpper);
  }
  if (lowerDataReady) {
    lowerDataReady = false;
    readAndUpdateIMU(mpuLower, madgwickLower);
  }
}
