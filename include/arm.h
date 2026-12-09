#pragma once
#include <cstdint>

// ---- arm constants ----
const double  ARM_TARGET_TOLERANCE = 4.0;

const int32_t ARM_MAX_VOLTAGE      = 12000;
const int32_t ARM_MEDIUM_VOLTAGE   = 12000;
const int32_t ARM_APPROACH_VOLTAGE = 12000;
const int32_t ARM_FINAL_VOLTAGE    = 2500;
const int32_t ARM_HOLD_VOLTAGE     = 3500;

// blocking = true  -> returns when the arm is done
// blocking = false -> starts the move and returns immediately; pair it with waitUntilArm()
void moveArmAuton(double targetAngle, int timeoutMs = 3000, bool blocking = true);

// Blocks until the arm has travelled `degrees` from where the current move started.
// Returns true if it got there; false on timeout, finish-short, or cancel.
bool waitUntilArm(double degrees, int timeoutMs = 3000);

// Like chassis.waitUntilDone(), for the arm.
void waitUntilArmDone(int timeoutMs = 3000);

// Waits until the arm is within ARM_TARGET_TOLERANCE of an ABSOLUTE position.
// Returns false if it never gets there before the timeout (it used to wait forever).
bool waitForArmAngle(double targetDegrees, int timeoutMs = 3000);