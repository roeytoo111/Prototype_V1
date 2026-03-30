// =============================================================================
//  prototype_v1.ino — Posture monitor entry point (thin shell)
//
//  All logic lives in:
//    config.hpp, quaternion, madgwick_filter, imu_manager, posture_monitor,
//    app_fsm (non-blocking FSM).
// =============================================================================

#include "app_fsm.hpp"

void setup() {
  postureAppSetup();
}

void loop() {
  postureAppLoop();
}
