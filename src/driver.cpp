#include "driver.h"
#include "robot.h"
#include "lift.h"       // HEIGHT_TABLE_CALIBRATED, liftAngleFromHeight, enableDriverLiftPID, ...
#include <cmath>
#include <cstdint>

// =====================================================================
// PIN HEIGHTS
// =====================================================================

// Seated pin-bottom height needed to score pin 1..4, in inches.
// Each pin+cup pair adds 10 in, and a pair is scored at a time, so every pin is
// 10 in above the previous one.
//   neutral pin 1 = 8.77 (goal top) - 2.93 (insert depth) = 5.84
//   alliance pin 1 = 3.25 - 2.93 = 0.32, clamped to 1.00 (lift cannot go lower)
// Neutral pin 4 (35.84 in) is above the top of the table; it will go as high as
// the lift can and no further. Change the 33.0 in the lift height table (lift.cpp) once measured.
const double kNeutralPinIn[4]  = {1, 15.84, 20.84, 26.84};
const double kAlliancePinIn[4] = {1.00, 9.32, 16.32, 22.32}; // {1.00, 10.32, 17.32, 23.32}

// =====================================================================
// SEQUENCE CONSTANTS (tune these). const at file scope is private to this file.
// =====================================================================
const double SEQ_OVER_IN  = 1.0;    // lift goes this far above the goal height
const double SEQ_DROP_IN  = 5.0;    // then comes down this far so the pin sits in the cup
                                    // (pin ends 1 in below table value; set 2.0 to end exactly at it)

// Alliance goal, first pin only: do NOT move the lift, just flip the arm (raise the
// arm, flip it to the front, release the claw, reset the arm). Set false to put the
// lift back into that sequence.
const bool ALLIANCE_PIN1_ARM_ONLY = true;

// Every scoring sequence (neutral and alliance, all 4 pins): after the claw releases the
// pin, drive straight BACKWARD this many inches, then start the reset. Set SEQ_BACKUP_IN
// to 0 to turn it off.
// The sequence drives the wheels itself during this, the joysticks are ignored until it ends.
const double   SEQ_BACKUP_IN         = 1.0;   // inches to drive backward after the release
const double   SEQ_BACKUP_SPEED      = 20;    // move() units, always applied backward
const double   SEQ_BACKUP_KH         = 2.0;   // heading hold gain, move() units per degree
const uint32_t SEQ_BACKUP_TIMEOUT_MS = 800;   // safety net: stop backing up after this long either way

// Arm rotation quantities, in arm motor degrees, relative to where the arm is when it starts.
const double SEQ_ARM_RAISE_ROT = 500;   // arm up before/while the lift rises
const double SEQ_ARM_FLIP_ROT  = 900;   // total rotation from start to fully flipped to the front
const uint32_t SEQ_RELEASE_MS  = 92;    // how long the claw spins in reverse to let go
const uint32_t SEQ_LIFT_DELAY_MS = 153; // lift waits this long after the arm starts moving
const uint32_t SEQ_FLIP_DELAY_MS = 46;  // after the lift reaches height, wait this long before the arm flips
const double   SEQ_FLIP_LIFT_TOL = 20.0;    // arm starts flipping once the lift is within this many degrees of its height
const uint32_t SEQ_RAISE_TIMEOUT_MS = 1500; // flip anyway if the lift/arm have not got there after this long (was 4000)
const int32_t  SEQ_FLIP_VOLTAGE      = 12000; // arm voltage during the flip (full power, same as the other arm moves)
const int32_t  SEQ_FLIP_HOLD_VOLTAGE = 5500;  //4000 arm keeps pressing down with this once it is flipped (same as auton hold)
const uint32_t SEQ_ARM_SETTLE_MS = 61;  // after the arm reaches the flip position, wait this long before the lift lowers
const uint32_t SEQ_PRE_RELEASE_MS = 8;  // after the lift lowers, wait at least this long before the claw lets go

// Alliance pin 1 is arm-only. Keep its original timing from before the other
// scoring sequences were shortened.
const uint32_t ALLIANCE_PIN1_FLIP_DELAY_MS = 150;
const uint32_t ALLIANCE_PIN1_ARM_SETTLE_MS = 200;
const uint32_t ALLIANCE_PIN1_RELEASE_MS = 600;
const uint32_t ALLIANCE_PIN1_RESET_ARM_BACK_DELAY_MS = 850;
const uint32_t ALLIANCE_PIN1_RESET_BACK_MIN_MS = 200;

// Reset. The arm flips back to straight up (the position it was raised to) while
// the lift starts descending. After SEQ_RESET_ARM_BACK_DELAY_MS the arm continues
// back to its resting position. The reset ends when the lift is down and the arm
// has stopped; the max is only a safety net.
const uint32_t SEQ_RESET_ARM_BACK_DELAY_MS = 260;   // arm stops at upright this long, then continues back
const int32_t  SEQ_RESET_ARM_UP_VOLTAGE    = 12000; // arm voltage flipping back to straight up
const int32_t  SEQ_RESET_ARM_BACK_VOLTAGE  = 6000;  // arm voltage for the final move back (was -6000)
const uint32_t SEQ_RESET_BACK_MIN_MS = 61;    // after the arm starts going back, never finish before this
const uint32_t SEQ_RESET_MAX_MS = 1500;       // backup timeout
const uint32_t SEQ_QUICK_RESET_MAX_MS = 2500; // L1 quick reset: safety timeout (longer, the lift may start from the top)
const double   SEQ_RESET_LIFT_DONE_DEG = 5.0; // lift counts as "all the way down" at or below this

// Extra lift height per pin (inches), added on top of the pin height tables.
// Zero now that the tables use the 10 in per pair spacing. Nudge a pin here if it is off.
const double SEQ_PIN_EXTRA_IN[4] = {0.0, 0.0, 0.0, 0.0};

// =====================================================================
// SHARED ARM STATE (declared extern in driver_scoring.h)
// =====================================================================
int      lastArmDirection = 0;      // 1 = up push, 2 = up brake-hold, -1 = down hold, 0 = none
bool     armMoveRunning = false;    // R2 / L2 position move in progress
double   armMoveTarget = 0;
uint32_t armMoveStart = 0;
bool     armCoast = false;

void setArmBrake(bool coast) {
    if (coast != armCoast) {
        arm.set_brake_mode(coast ? pros::E_MOTOR_BRAKE_COAST : pros::E_MOTOR_BRAKE_HOLD);
        armCoast = coast;
    }
}

// =====================================================================
// SCORING SEQUENCE
// =====================================================================

// exported (opcontrol reads these)
SeqState seqState = SEQ_IDLE;
bool seqResetNow = false;     // true = L1 quick reset: lift down and arm back at once, nothing else

// private to this file
static uint32_t seqStateStart = 0;
static double seqBaseArm = 0;
static double seqHeightIn = 0;
static bool seqArmHeld = false;
static bool seqNoLift = false;       // true = this run only flips the arm, the lift is never moved
static uint32_t seqFlipArrive = 0;   // time the arm reached the flip position, 0 = not yet
static bool seqDoBackup = false;     // true = drive backward SEQ_BACKUP_IN inches after the release (every pin)
static lemlib::Pose seqBackupStart(0, 0, 0);   // pose when the backup began
static double seqBackupHeading = 0;            // IMU heading held during the backup

bool seqActive() { return seqState != SEQ_IDLE; }

static void seqEnter(SeqState s) {
    seqState = s;
    seqStateStart = pros::millis();
}

void startSequence(bool neutral, int pin) {
    if (!HEIGHT_TABLE_CALIBRATED) {
        controller.rumble("---");
        return;
    }
    seqHeightIn = (neutral ? kNeutralPinIn[pin] : kAlliancePinIn[pin]) + SEQ_PIN_EXTRA_IN[pin];

    // Alliance goal, first pin: arm only, the lift stays where it is.
    seqNoLift = ALLIANCE_PIN1_ARM_ONLY && !neutral && pin == 0;

    // Every pin, neutral and alliance: back up SEQ_BACKUP_IN inches after the release.
    seqDoBackup = SEQ_BACKUP_IN > 0;
    seqResetNow = false;

    armMoveRunning = false;
    setArmBrake(false);
    seqBaseArm = arm.get_position();
    arm.move_absolute(seqBaseArm + SEQ_ARM_RAISE_ROT, 200);
    seqArmHeld = false;

    // The lift does NOT move yet. Hold it still until the arm is up.
    liftPIDEnabled = false;
    liftLeft.brake();
    liftRight.brake();

    seqEnter(SEQ_ARM_UP);
}

void cancelSequence() {
    seqState = SEQ_IDLE;
    seqResetNow = false;
    liftPIDEnabled = false;
    liftLeft.brake();
    liftRight.brake();
    arm.brake();
    lastArmDirection = 0;
}

// Starts the reset: lift down and arm back to upright, driven in SEQ_RESET.
static void seqBeginReset() {
    liftPIDEnabled = false;
    liftLeft.set_current_limit(750); //300
    liftRight.set_current_limit(750); //300
    seqEnter(SEQ_RESET);
}

// L1: reset lift and arm to the back at once. No flip, no backup, no waiting for
// the arm to reach upright first.
void startQuickReset() {
    armMoveRunning = false;
    seqNoLift = false;
    seqDoBackup = false;
    seqResetNow = true;
    setArmBrake(false);
    seqBeginReset();
}

void updateSequence() {
    const uint32_t t = pros::millis() - seqStateStart;

    switch (seqState) {
    case SEQ_ARM_UP: {
        // Arm is moving up. Lift stays put for SEQ_LIFT_DELAY_MS so the arm is
        // well clear before the lift starts rising.
        if (!seqArmHeld && arm.get_position() >= seqBaseArm + SEQ_ARM_RAISE_ROT - 5.0) {
            arm.brake();
            seqArmHeld = true;
        }

        if (seqNoLift) {
            // No lift to wait for. Flip as soon as the arm is up (or the same
            // safety timeout as the normal sequence).
            if ((seqArmHeld && t >= ALLIANCE_PIN1_FLIP_DELAY_MS) || t >= SEQ_RAISE_TIMEOUT_MS) {
                arm.move_voltage(SEQ_FLIP_VOLTAGE);
                seqFlipArrive = 0;
                seqEnter(SEQ_FLIP);
            }
            break;
        }

        if (t >= SEQ_LIFT_DELAY_MS) {
            enableDriverLiftPID();
            setDriverLiftTarget(liftAngleFromHeight(seqHeightIn + SEQ_OVER_IN));
            seqEnter(SEQ_RAISE);
        }
        break;
    }
    case SEQ_RAISE: {
        // Lift is rising. Arm brakes at its raised position if it has not already.
        if (!seqArmHeld && arm.get_position() >= seqBaseArm + SEQ_ARM_RAISE_ROT - 5.0) {
            arm.brake();
            seqArmHeld = true;
        }
        // Flip as soon as the lift is CLOSE to height. Waiting for it to fully
        // settle (3 deg) is what caused the long pause, the last few degrees creep.
        const bool liftClose = liftSensorOK &&
                               std::fabs(liftTarget - liftAngleNow) <= SEQ_FLIP_LIFT_TOL;
        if ((seqArmHeld && t >= SEQ_FLIP_DELAY_MS && liftClose) || t >= SEQ_RAISE_TIMEOUT_MS) {
            arm.move_voltage(SEQ_FLIP_VOLTAGE);
            seqFlipArrive = 0;
            seqEnter(SEQ_FLIP);
        }
        break;
    }
    case SEQ_FLIP: {
        // Full voltage the whole way, then a steady press-down hold. move_absolute
        // slows down and gives up short of the end under load, this does not.
        // Counts as arrived when the arm reaches the target, OR when it stops moving
        // (it has hit its end stop), so a too-big SEQ_ARM_FLIP_ROT cannot stall it.
        const double flipTarget = seqBaseArm + SEQ_ARM_FLIP_ROT;
        arm.move_voltage(seqFlipArrive == 0 ? SEQ_FLIP_VOLTAGE : SEQ_FLIP_HOLD_VOLTAGE);

        const bool atTarget = arm.get_position() >= flipTarget - 5.0;
        const bool stalled  = t >= 300 && std::fabs(arm.get_actual_velocity()) < 5.0;
        if ((atTarget || stalled) && seqFlipArrive == 0) {
            seqFlipArrive = pros::millis();
            arm.move_voltage(SEQ_FLIP_HOLD_VOLTAGE);
        }
        const bool armSettled = seqFlipArrive != 0 &&
                                pros::millis() - seqFlipArrive >=
                                    (seqNoLift ? ALLIANCE_PIN1_ARM_SETTLE_MS : SEQ_ARM_SETTLE_MS);
        if (armSettled || t >= 3000) {
            seqFlipArrive = 0;
            arm.move_voltage(SEQ_FLIP_HOLD_VOLTAGE);   // keep pressing down through lower + release
            if (seqNoLift) {
                // Arm only: nothing to lower, go straight to the release.
                seqEnter(SEQ_RELEASE);
            }
            else {
                // come down 3 inches from the raised height
                setDriverLiftTarget(liftAngleFromHeight(seqHeightIn + SEQ_OVER_IN - SEQ_DROP_IN));
                seqEnter(SEQ_LOWER);
            }
        }
        break;
    }
    case SEQ_LOWER:
        if ((t >= SEQ_PRE_RELEASE_MS && liftSettled()) || t >= 383) seqEnter(SEQ_RELEASE);
        break;

    case SEQ_RELEASE:
        // claw reverse is applied in the claw section of opcontrol
        if (t >= (seqNoLift ? ALLIANCE_PIN1_RELEASE_MS : SEQ_RELEASE_MS)) {
            if (seqDoBackup) {
                // Drive back first, the reset starts when that ends.
                seqBackupStart = chassis.getPose();
                seqBackupHeading = imu.get_rotation();
                seqEnter(SEQ_BACKUP);
            }
            else {
                seqBeginReset();
            }
        }
        break;

    case SEQ_BACKUP: {
        // The sequence drives the wheels here, opcontrol skips the joysticks.
        // The claw keeps spinning in reverse (see the claw section) so the pin
        // stays released while the robot pulls away.
        const lemlib::Pose p = chassis.getPose();
        const double moved = std::hypot(p.x - seqBackupStart.x, p.y - seqBackupStart.y);

        if (moved >= SEQ_BACKUP_IN || t >= SEQ_BACKUP_TIMEOUT_MS) {
            leftMotors.brake();
            rightMotors.brake();
            seqBeginReset();
            break;
        }

        // Hold the heading so it backs out straight. IMU rotation increases
        // clockwise and positive turn is clockwise.
        double turn = SEQ_BACKUP_KH * (seqBackupHeading - imu.get_rotation());
        if (turn > 20) turn = 20;
        if (turn < -20) turn = -20;

        // Backward only. Steering can slow one side but never drives it forward.
        double l = -SEQ_BACKUP_SPEED + turn;
        double r = -SEQ_BACKUP_SPEED - turn;
        if (l > 0) l = 0;
        if (r > 0) r = 0;
        leftMotors.move(l);
        rightMotors.move(r);
        break;
    }

    case SEQ_RESET: {
        // Lift starts going down immediately (skipped on an arm-only run, the lift
        // never left the bottom).
        if (!seqNoLift) {
            liftLeft.move_voltage(-8000);
            liftRight.move_voltage(-8000);
        }

        // Arm first flips back to straight up (where it was raised to) while the
        // lift descends. After SEQ_RESET_ARM_BACK_DELAY_MS it continues back.
        // The L1 quick reset skips that and sends the arm straight back.
        const uint32_t armBackDelay = seqNoLift ? ALLIANCE_PIN1_RESET_ARM_BACK_DELAY_MS
                                                : SEQ_RESET_ARM_BACK_DELAY_MS;
        const bool armBackPhase = seqResetNow || t >= armBackDelay;
        if (!armBackPhase) {
            const double upright = seqBaseArm + SEQ_ARM_RAISE_ROT;
            if (arm.get_position() > upright + 5.0) arm.move_voltage(-SEQ_RESET_ARM_UP_VOLTAGE);
            else arm.brake();
        }
        else {
            arm.move_voltage(-SEQ_RESET_ARM_BACK_VOLTAGE);
        }

        // PID is off during the reset, so the lift task is not updating the angle.
        getLiftAngle();
        const bool liftDown   = seqNoLift || (liftSensorOK && liftAngleNow <= SEQ_RESET_LIFT_DONE_DEG);
        const bool armStopped = std::fabs(arm.get_actual_velocity()) < 5.0;
        const uint32_t backStart = seqResetNow ? 0 : armBackDelay;
        const uint32_t backMin = seqNoLift ? ALLIANCE_PIN1_RESET_BACK_MIN_MS
                                           : SEQ_RESET_BACK_MIN_MS;
        const bool backLongEnough = t >= backStart + backMin;
        const uint32_t resetMax = seqResetNow ? SEQ_QUICK_RESET_MAX_MS : SEQ_RESET_MAX_MS;

        if ((backLongEnough && liftDown && armStopped) || t >= resetMax) {
            liftLeft.brake();
            liftRight.brake();
            arm.brake();
            lastArmDirection = -1;   // arm is down, so the claw can pull a pin without drag
            seqResetNow = false;
            seqState = SEQ_IDLE;     // claw resumes idle spin immediately
        }
        break;
    }

    default:
        break;
    }
}