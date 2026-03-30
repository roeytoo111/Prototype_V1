// =============================================================================
//  app_fsm.hpp — Non-blocking application state machine (posture monitor)
//
//  Owns high-level transitions; hardware sampling stays in imu_manager /
//  posture_monitor. Call postureAppSetup() once, then postureAppLoop() from
//  Arduino loop() (must run frequently so DRDY flags are drained).
// =============================================================================
#pragma once

void postureAppSetup();
void postureAppLoop();
