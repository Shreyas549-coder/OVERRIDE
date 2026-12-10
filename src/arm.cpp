#include "arm.h"
#include "robot.h"      // arm
#include <atomic>
#include <cmath>

// ---- arm motion state, shared with waitUntilArm() (private to this file) ----
static std::atomic<int>  armMotionId{0};        // bumps every call, so a new move cancels the old one
static std::atomic<bool> armMotionActive{false};
static double armMotionStart  = 0;              // arm position when the move began
static double armMotionTarget = 0;

// The actual move loop. Quits quietly if a newer arm move has taken over.
// Same voltage behavior as the driver scoring macro, by direction: forward 12000,
// back 6000, then a steady hold voltage once it arrives or hits its end stop.
static void armMotionLoop(double targetAngle, int timeoutMs, int myId) {
    int elapsed = 0;

    while (elapsed < timeoutMs) {
        if (myId != armMotionId.load()) return;          // superseded by a newer call

        const double error = targetAngle - arm.get_position();
        if (std::fabs(error) <= ARM_TARGET_TOLERANCE) break;

        // Stalled against an end stop: stop pushing at full power (this is what burns the motor).
        if (elapsed >= ARM_STALL_GRACE_MS && std::fabs(arm.get_actual_velocity()) < ARM_STALL_VELOCITY) break;

        // Direction matters, same as the driver macro: full power forward, gentler going back.
        arm.move_voltage(error > 0 ? ARM_FORWARD_VOLTAGE : -ARM_BACK_VOLTAGE);
        pros::delay(10);
        elapsed += 10;
    }

    if (myId == armMotionId.load()) {                    // arrived, stalled, or timed out
        arm.move_voltage(targetAngle > 0 ? ARM_FORWARD_HOLD_VOLTAGE : -ARM_BACK_HOLD_VOLTAGE);
        armMotionActive = false;
    }
}

// blocking = true  -> returns when the arm is done
// blocking = false -> starts the move and returns immediately; pair it with waitUntilArm()
void moveArmAuton(double targetAngle, int timeoutMs, bool blocking) {
    targetAngle = (targetAngle >= 0) ? 90.0 : -90.0;

    // Set the state HERE, not inside the task, so waitUntilArm() called on the
    // very next line can never read stale values.
    const int myId = ++armMotionId;
    armMotionStart  = arm.get_position();
    armMotionTarget = targetAngle;
    armMotionActive = true;

    if (blocking) {
        armMotionLoop(targetAngle, timeoutMs, myId);
    } else {
        pros::Task([=]() { armMotionLoop(targetAngle, timeoutMs, myId); });
    }
}

// Returns true if the arm travelled `degrees`; false on timeout, finish-short, or cancel.
bool waitUntilArm(double degrees, int timeoutMs) {
    const int myId = armMotionId.load();
    const double dir = (armMotionTarget >= armMotionStart) ? 1.0 : -1.0;
    int elapsed = 0;

    while (armMotionActive && myId == armMotionId.load() && elapsed < timeoutMs) {
        if (dir * (arm.get_position() - armMotionStart) >= degrees) return true;
        pros::delay(10);
        elapsed += 10;
    }
    return false;
}

// Like chassis.waitUntilDone(), for the arm.
void waitUntilArmDone(int timeoutMs) {
    const int myId = armMotionId.load();
    int elapsed = 0;
    while (armMotionActive && myId == armMotionId.load() && elapsed < timeoutMs) {
        pros::delay(10);
        elapsed += 10;
    }
}

// Wait until the arm is within tolerance of the requested ABSOLUTE position.
bool waitForArmAngle(double targetDegrees, int timeoutMs) {
    int elapsed = 0;
    while (elapsed < timeoutMs) {
        if (std::fabs(arm.get_position() - targetDegrees) <= ARM_TARGET_TOLERANCE) return true;
        pros::delay(10);
        elapsed += 10;
    }
    return false;
}