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

// ---- "parked against an end stop" memory ----
// Set when a move finishes and the arm is sitting under hold voltage. moveArmAuton()
// uses it to skip a full-power push into a stop the arm is already resting on.
static std::atomic<int> armHoldDir{0};          // +1 / -1 = parked at that end, 0 = unknown or coasting
static std::atomic<int> armHoldPosDeg{0};       // where it was parked, in whole motor degrees

// The actual move loop. Quits quietly if a newer arm move has taken over.
// Forward 12000, back 12000, then a steady hold voltage once it arrives or hits its end stop.
static void armMotionLoop(double targetAngle, int timeoutMs, int myId) {
    int elapsed = 0;

    while (elapsed < timeoutMs) {
        if (myId != armMotionId.load()) return;          // superseded by a newer call

        const double error = targetAngle - arm.get_position();
        if (std::fabs(error) <= ARM_TARGET_TOLERANCE) break;

        // Stalled against an end stop: stop pushing at full power (this is what burns the motor).
        if (elapsed >= ARM_STALL_GRACE_MS && std::fabs(arm.get_actual_velocity()) < ARM_STALL_VELOCITY) break;

        // Direction matters, same as the driver macro.
        arm.move_voltage(error > 0 ? ARM_FORWARD_VOLTAGE : -ARM_BACK_VOLTAGE);
        pros::delay(10);
        elapsed += 10;
    }

    if (myId == armMotionId.load()) {                    // arrived, stalled, or timed out
        const int dir = (targetAngle > 0) ? 1 : -1;
        arm.move_voltage(dir > 0 ? ARM_FORWARD_HOLD_VOLTAGE : -ARM_BACK_HOLD_VOLTAGE);
        armHoldPosDeg = (int)std::lround(arm.get_position());
        armHoldDir = dir;                                // remember we are parked at this end
        armMotionActive = false;
    }
}

// blocking = true  -> returns when the arm is done
// blocking = false -> starts the move and returns immediately; pair it with waitUntilArm()
void moveArmAuton(double targetAngle, int timeoutMs, bool blocking) {
    targetAngle = (targetAngle >= 0) ? 90.0 : -90.0;
    const int dir = (targetAngle > 0) ? 1 : -1;

    // Coming out of armReleaseToBands(): normal auton control again.
    if (armCoasting) {
        arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        armCoasting = false;
        armHoldDir = 0;
    }

    // Set the state HERE, not inside the task, so waitUntilArm() called on the
    // very next line can never read stale values.
    const int myId = ++armMotionId;                      // also cancels any older arm move
    armMotionStart  = arm.get_position();
    armMotionTarget = targetAngle;

    // Already parked against this end stop and not moving? Then there is nothing to
    // do except keep the hold voltage on. This is what stops repeat calls (reset()
    // when the arm is already down) from ramming the stop at full power for 300 ms.
    if (armHoldDir.load() == dir &&
        std::fabs(arm.get_position() - armHoldPosDeg.load()) <= ARM_ALREADY_PARKED_DEG &&
        std::fabs(arm.get_actual_velocity()) < ARM_STALL_VELOCITY) {
        arm.move_voltage(dir > 0 ? ARM_FORWARD_HOLD_VOLTAGE : -ARM_BACK_HOLD_VOLTAGE);
        armMotionActive = false;
        return;
    }

    armHoldDir = 0;                                      // we are about to move, so we are not parked anymore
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
    armHoldDir = 0;                   // no longer parked at an end stop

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