#include "arm.h"
#include "robot.h"      // arm
#include <atomic>
#include <cmath>

// ---- arm motion state, shared with waitUntilArm() (private to this file) ----
static std::atomic<int>  armMotionId{0};        // bumps every call, so a new move cancels the old one
static std::atomic<bool> armMotionActive{false};
static double armMotionStart  = 0;              // arm position when the move began
static double armMotionTarget = 0;
static bool   armCoasting = false;              // true = armReleaseToBands() left the arm coasting; next moveArmAuton() re-holds it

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

    // Coming out of armReleaseToBands(): normal auton control again.
    if (armCoasting) {
        arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        armCoasting = false;
    }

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

// Coast the arm so the rubber bands pull it up and it stops dragging.
//   maxMs = 0 (default): returns right away and the arm keeps coasting until the NEXT
//                        moveArmAuton() call, which puts it back in HOLD mode itself.
//   maxMs > 0:           also waits until the arm stops moving (or maxMs), then goes
//                        back to HOLD at wherever the bands left it, and blocks while it waits.
void armReleaseToBands(int maxMs) {
    ++armMotionId;                    // cancels any running arm move / task so it stops driving the arm
    armMotionActive = false;

    arm.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    arm.move_voltage(0);

    if (maxMs <= 0) {
        armCoasting = true;           // moveArmAuton() clears this
        return;
    }

    int elapsed = 0;
    while (elapsed < maxMs) {
        pros::delay(10);
        elapsed += 10;
        if (elapsed >= ARM_RELEASE_MIN_MS && std::fabs(arm.get_actual_velocity()) < ARM_STALL_VELOCITY) break;
    }

    armCoasting = false;
    arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    arm.brake();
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