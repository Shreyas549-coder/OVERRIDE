#pragma once
#include <cstdint>

// ---- arm constants ----
const double  ARM_TARGET_TOLERANCE = 4.0;

// Voltages for the autonomous arm moves, by direction.
// Positive target = flip forward, negative target = move back to rest.
//   forward travel  = SEQ_FLIP_VOLTAGE            = 12000
//   forward hold    = SEQ_FLIP_HOLD_VOLTAGE       = 5500  (presses down)
//   back travel     = SEQ_RESET_ARM_BACK_VOLTAGE  = 6000
//   back hold       = the driver just brakes at rest, so this keeps the old auton 4000
const int32_t ARM_FORWARD_VOLTAGE      = 5000;
const int32_t ARM_FORWARD_HOLD_VOLTAGE = 12000;
const int32_t ARM_BACK_VOLTAGE         = 12000;
const int32_t ARM_BACK_HOLD_VOLTAGE    = 12000;

// Old names kept so other files still compile.
const int32_t ARM_MAX_VOLTAGE      = ARM_FORWARD_VOLTAGE;
const int32_t ARM_MEDIUM_VOLTAGE   = ARM_FORWARD_VOLTAGE;
const int32_t ARM_APPROACH_VOLTAGE = ARM_FORWARD_VOLTAGE;
const int32_t ARM_FINAL_VOLTAGE    = ARM_BACK_VOLTAGE;
const int32_t ARM_HOLD_VOLTAGE     = ARM_FORWARD_HOLD_VOLTAGE;

// Stall protection, same as the driver flip: after ARM_STALL_GRACE_MS, if the arm
// is slower than ARM_STALL_VELOCITY (rpm) it has hit its end stop, so the move ends
// and drops to hold voltage instead of pushing until the timeout.
const int     ARM_STALL_GRACE_MS   = 300;
const double  ARM_STALL_VELOCITY   = 5.0;
const int     ARM_RELEASE_MIN_MS   = 100;   // armReleaseToBands waits at least this long before checking for "stopped"

// If moveArmAuton() is asked to go to the end stop the arm is ALREADY parked
// against (still within this many motor degrees of where it stopped, and not
// moving), it just keeps the hold voltage. Without this, every repeat call
// (like reset() when the arm is already down) rams the stop at 12000 for the
// whole ARM_STALL_GRACE_MS, which is full stall current and a lot of heat.
const double  ARM_ALREADY_PARKED_DEG = 20.0;

// Lets go of the arm so the rubber bands pull it up and it stops dragging.
// It cancels any arm move that is running and coasts the arm at 0 V.
//   maxMs = 0 (default): returns immediately; the arm keeps coasting until the NEXT
//                        moveArmAuton() call, which restores HOLD mode itself.
//   maxMs > 0:           blocks until the arm stops moving (or maxMs), then restores
//                        HOLD mode and holds wherever the bands left it.
void armReleaseToBands(int maxMs = 0);

// blocking = true  -> returns when the arm is done
// blocking = false -> starts the move and returns immediately; pair it with waitUntilArm()
// If the arm is already parked at that end (see ARM_ALREADY_PARKED_DEG) this returns
// right away with the hold voltage on, and waitUntilArm() will return false for it.
void moveArmAuton(double targetAngle, int timeoutMs = 3000, bool blocking = true);

// Blocks until the arm has travelled `degrees` from where the current move started.
// Returns true if it got there; false on timeout, finish-short, or cancel.
bool waitUntilArm(double degrees, int timeoutMs = 3000);

// Like chassis.waitUntilDone(), for the arm.
void waitUntilArmDone(int timeoutMs = 3000);

// Waits until the arm is within ARM_TARGET_TOLERANCE of an ABSOLUTE position.
// Returns false if it never gets there before the timeout (it used to wait forever).
bool waitForArmAngle(double targetDegrees, int timeoutMs = 3000);