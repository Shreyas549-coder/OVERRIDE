#include "lift.h"
#include "robot.h"      // liftRot, liftLeft, liftRight
#include <cmath>
#include <cstdint>
#include <mutex>

// =====================================================================
// EXPORTED STATE (declared extern in lift.h)
// =====================================================================

// kP, kI, kD, windupRange, integral cap.
// Starting gains for the on-robot test; adjust from measured response.
// kD acts on degrees moved per loop, so keep the 10 ms loop while tuning.
LiftPID liftPID(1.6, 0.0, 0.16, 10, 20);

// Driver-control copy of the lift PID. Tune this one freely, autonomous keeps liftPID.
LiftPID driverLiftPID(1.6, 0.0, 0.16, 10, 20);

// Which PID the lift task is running. Autonomous = liftPID, driver = driverLiftPID.
LiftPID* activeLiftPID = &liftPID;

double liftTarget = 0;     // current target, in lift degrees
double liftLastOutput = 0;

bool liftPIDEnabled = false;   // false = manual driver control, true = PID active
bool liftAutonomousMode = false;

// Tuning scratch value. Global so the screen task can print it, because only
// ONE task in this program is allowed to touch the brain screen.
double liftTestHold = 0;

// How far initialize() has got. Shown on brain screen line 7 so a startup that
// hangs is visible, instead of looking like the whole program is dead.
const char* initStage = "boot";

// Telemetry, written by liftTask and read by the screen task. PID and FF are
// kept apart on purpose: when the lift sits at the wrong height, seeing which
// of the two is winning tells you immediately whether the table is wrong or
// the gains are.
double liftAngleNow = 0;    // last trusted angle, in lift degrees
bool   liftSensorOK = true;

// =====================================================================
// PRIVATE TO THIS FILE (nothing else uses these)
// =====================================================================

// How much of the downward command to actually use. Descending is gravity
// assisted, so the full negative command is never needed and only makes the
// arrival harder. 1.0 is the old behaviour, 0.7 is roughly 70 percent.
//
// Worth knowing what this can and cannot do: it caps how hard the motors pull
// the lift down, but it cannot slow a lift that is already falling under its own
// weight. Braking a fall needs a POSITIVE command, which is kD's job, not this.
static const double LIFT_DOWN_SCALE = 0.7;

// Autonomous descent protection. Gravity can keep accelerating the lift after
// a lower target creates a large negative PID command.
static const double LIFT_AUTON_DOWN_MAX = 85.0;
static const double LIFT_AUTON_DOWN_SLEW = 35.0;
static const double LIFT_AUTON_BOTTOM_HOLD = 20.0; // move() units, only at a 0-degree target

static double liftSlewRate = 60;   // output change allowed per 10 ms loop, tune this LAST
static const double maxVoltage = 127;

static double liftPIDNow = 0;      // PID part of the last output
static double liftFFNow = 0;       // feedforward part of the last output

// Ratio between the rotation sensor and the lift arm.
static const double LIFT_GEAR_RATIO = 0.71428571428;

// liftSettled() counts as settled inside this many lift degrees of the target.
static const double LIFT_SETTLE_TOL = 3.0;

// Guards setLiftTarget() when it is called from several PROS tasks.
static pros::Mutex lift_mutex;

// ---------------------------------------------------------------------
// GRAVITY FEEDFORWARD TABLE
//
// Run with LIFT_TUNE_MODE 1. At each angle, let go of the jog buttons and tap
// X or Y until the lift sits perfectly still, then write that hold number here.
// These are motor commands in the -127 to 127 range, same units as move().
//
// This replaces the old liftKG * cos(angle). On this lift gravity is hardest
// near the TOP, and cos() peaks at the BOTTOM and goes negative past 90, so the
// old feedforward was pushing down exactly where the lift needed the most help.
// ---------------------------------------------------------------------
// DO NOT GUESS THESE. {0, 20, 60, 110, 150, 170} is what made the step test
// send the lift to the ceiling on every button. Two problems with it:
//   1. 150 and 170 are outside the -127..127 range move() accepts, so near the
//      top the output pinned at 127 and the PID had no authority at all.
//   2. It rose 1.25 command units per degree between 114 and 154 while kP was
//      0.5. You need kP > d(feedforward)/d(angle) or there is no angle where
//      PID + FF balances, and it runs away upward with no equilibrium. At
//      target 40 sitting at 220 it was still commanding about +73, which is
//      why Y never brought it back down.
// Measured in MODE 1. These are the angles the lift was actually parked at, not
// round numbers, because interpolating between real points beats rounding them.
// Angles must stay strictly increasing.
//
// The shape is what you want to see: nearly flat through the middle, then a
// step up near the top as the arm reaches out. Worst slope is 0.09 against a
// kP of 0.5, comfortably stable.
static const int kGN = 7;
static const double kGAngle[kGN] = {0, 49, 80, 109, 125, 177, 220};
static double       kGHold[kGN]  = {4,  5,  6,   6,   7,   8,  12};

// ---------------------------------------------------------------------
// LIFT DEGREES <-> HEIGHT
// Measured pairs: lift angle vs height of the BOTTOM OF THE PIN in inches.
// Both columns must be strictly increasing.
// ---------------------------------------------------------------------
static const int kHN = 6;
static const double kHAngle[kHN] = {0,   60,  120,  180,  220,  240};   // lift degrees
// The first five are measured. The 240 point (33.0 in) is an EXTRAPOLATION of the
// 180->220 slope (0.125 in/deg). Park the lift at 240, measure the bottom of the pin, and replace it.
static const double kHInch[kHN]  = {1,  7.5,   16, 25.5, 30.5, 33.0};

// =====================================================================
// FEEDFORWARD
// =====================================================================

double liftFF(double angle) {
   double ff = kGHold[kGN - 1];
   if (angle <= kGAngle[0]) {
       ff = kGHold[0];
   } else if (angle < kGAngle[kGN - 1]) {
       for (int i = 0; i < kGN - 1; i++) {
           if (angle <= kGAngle[i + 1]) {
               double t = (angle - kGAngle[i]) / (kGAngle[i + 1] - kGAngle[i]);
               ff = kGHold[i] + t * (kGHold[i + 1] - kGHold[i]);
               break;
           }
       }
   }
   if (ff >  LIFT_FF_MAX) ff =  LIFT_FF_MAX;
   if (ff < -LIFT_FF_MAX) ff = -LIFT_FF_MAX;
   return ff;
}

// Worst upward slope in the feedforward table, in command units per lift degree.
// This has to stay below kP or there is no angle where PID + FF balances and the
// lift runs away. Shown on brain screen line 7 next to kP.
double liftMaxFFSlope() {
   double worst = 0;
   for (int i = 0; i < kGN - 1; i++) {
       double s = (kGHold[i + 1] - kGHold[i]) / (kGAngle[i + 1] - kGAngle[i]);
       if (s > worst) worst = s;
   }
   return worst;
}

// =====================================================================
// READING THE LIFT ANGLE
//
// The old code unwrapped at raw 180, which is 252 lift degrees after the gear
// ratio. Max travel is 244.37, so there were only 8 degrees before the reading
// flipped negative and the PID slammed. Unwrapping at 300 instead means the
// only thing that wraps is dropping below zero, which is what you want.
// =====================================================================
// A wrong port or a loose cable makes get_position() return PROS_ERR, which is
// INT32_MAX. Divided down that is a 30 million degree reading, the error goes
// hugely negative, and the lift slams into the bottom stop and sits there. That
// looks exactly like a tuning problem and is not one, so it gets caught here
// and reported on brain screen line 6 instead.
double getLiftAngle() {
   std::int32_t raw = liftRot.get_position();

   if (raw == PROS_ERR || raw > 100000 || raw < -100000) {
       liftSensorOK = false;
       return liftAngleNow;      // freeze on the last good reading, do not slam
   }
   liftSensorOK = true;

   double sensorDeg = raw / 100.0;
   if (sensorDeg > 300.0) sensorDeg -= 360.0;
   liftAngleNow = sensorDeg / LIFT_GEAR_RATIO;
   return liftAngleNow;
}

// =====================================================================
// TARGETS AND PID ENABLE
// =====================================================================

// Travel limits, in lift degrees: LIFT_MIN and LIFT_MAX (lift.h).
// Measured max height was 244.37, so LIFT_MAX keeps margin.
void setLiftTarget(double angleDeg) {
   if (angleDeg < LIFT_MIN) angleDeg = LIFT_MIN;
   if (angleDeg > LIFT_MAX) angleDeg = LIFT_MAX;
   // Clear the integral only. lastAngle has to survive, or the derivative reads
   // a huge fake velocity on the next loop.
   if (std::fabs(angleDeg - liftTarget) > 0.5) liftPID.clearIntegral();
   liftTarget = angleDeg;
}

// call this right before enabling PID so it does not slam to an old target
void enableLiftPID() {
   activeLiftPID = &liftPID;
   double angle = getLiftAngle();
   liftTarget = angle;
   liftPID.reset(angle);
   liftLastOutput = liftFF(angle);   // seed the slew so it does not sag
   liftPIDEnabled = true;
}

// ---- driver lift PID helpers ----
void setDriverLiftTarget(double angleDeg) {
    if (angleDeg < LIFT_MIN) angleDeg = LIFT_MIN;
    if (angleDeg > LIFT_MAX) angleDeg = LIFT_MAX;
    if (std::fabs(angleDeg - liftTarget) > 0.5) driverLiftPID.clearIntegral();
    liftTarget = angleDeg;
}

// call right before using the driver PID so it does not slam to an old target
void enableDriverLiftPID() {
    double angle = getLiftAngle();
    liftTarget = angle;
    driverLiftPID.reset(angle);
    activeLiftPID = &driverLiftPID;
    liftLastOutput = liftFF(angle);
    liftPIDEnabled = true;
}

// Thread-safe wrapper for the lift, for calls made from other PROS tasks.
void moveLiftSafe(double target_deg) {
    std::lock_guard<pros::Mutex> lock(lift_mutex);
    setLiftTarget(target_deg);
}

// =====================================================================
// LIFT TASK (started once from initialize())
// =====================================================================

void liftTask() {
   while (true) {
       if (liftPIDEnabled) {
           double currentAngle = getLiftAngle();

           if (!liftSensorOK) {
               // No trustworthy position. Hold with the last feedforward rather
               // than running the loop on a garbage error.
               liftLeft.move(liftFFNow);
               liftRight.move(liftFFNow);
               pros::delay(10);
               continue;
           }

           const double previousAngle = activeLiftPID->lastAngle;
           liftPIDNow = activeLiftPID->update(liftTarget, currentAngle);
           liftFFNow = liftFF(currentAngle);

           double output = liftPIDNow + liftFFNow;

           // Soft travel limits. Past the top the loop may hold but never climb,
           // so a bad feedforward table cannot walk the lift into the stop.
           if (currentAngle >= LIFT_MAX && output > liftFFNow) output = liftFFNow;
           if (currentAngle <= LIFT_MIN && output < 0) output = 0;

           // Coming down, gravity is already doing most of the work, so a full
           // negative command just drops the lift onto its own stop. Scale the
           // downward half only. The upward half and the feedforward that holds
           // it in place are untouched.
           if (output < 0) output *= LIFT_DOWN_SCALE;

           if (liftAutonomousMode && output < 0) {
               // Cap the downward command in autonomous. Positive output is
               // left available so the D term can brake a falling lift.
               if (output < -LIFT_AUTON_DOWN_MAX) output = -LIFT_AUTON_DOWN_MAX;

               // Ramp into a stronger downward command gradually.
               if (output < liftLastOutput - LIFT_AUTON_DOWN_SLEW) {
                   output = liftLastOutput - LIFT_AUTON_DOWN_SLEW;
               }
           }

           // Once the lift has settled near zero, press gently against the
           // rubber bands. Never apply this while descending quickly or while
           // autonomous is targeting a raised position.
           if (liftAutonomousMode && liftTarget <= LIFT_MIN &&
               currentAngle <= 5.0 && currentAngle - previousAngle >= -0.5 &&
               output > -LIFT_AUTON_BOTTOM_HOLD) {
               output = -LIFT_AUTON_BOTTOM_HOLD;
           }

           if (output > maxVoltage) output = maxVoltage;
           if (output < -maxVoltage) output = -maxVoltage;

           if (output > liftLastOutput + liftSlewRate) output = liftLastOutput + liftSlewRate;
           if (output < liftLastOutput - liftSlewRate) output = liftLastOutput - liftSlewRate;
           liftLastOutput = output;

           liftLeft.move(output);
           liftRight.move(output);
       }
       pros::delay(10);
   }
}

// =====================================================================
// WAITING ON THE LIFT
// =====================================================================

bool liftSettled() {
    return liftSensorOK && std::fabs(liftTarget - liftAngleNow) <= LIFT_SETTLE_TOL;
}

// Blocks until the lift passes angleDeg (absolute lift degrees, the same numbers
// you pass to setLiftTarget). The direction comes from where the lift is now
// versus its current target, so call this right AFTER setLiftTarget().
bool waitUntilLift(double angleDeg, int timeoutMs) {
    const bool goingUp = liftTarget >= liftAngleNow;

    // Target is short of the trigger angle, so it would never be reached.
    if (goingUp ? (angleDeg > liftTarget) : (angleDeg < liftTarget)) return false;

    int elapsed = 0;
    while (elapsed < timeoutMs) {
        if (!liftSensorOK) return false;
        if (goingUp ? (liftAngleNow >= angleDeg) : (liftAngleNow <= angleDeg)) return true;
        pros::delay(10);
        elapsed += 10;
    }
    return false;
}

// =====================================================================
// LIFT DEGREES <-> HEIGHT (linear interpolation through the tables above)
// =====================================================================

static double interpTable(const double* xs, const double* ys, int n, double x) {
    if (x <= xs[0]) return ys[0];
    if (x >= xs[n - 1]) return ys[n - 1];
    for (int i = 0; i < n - 1; i++) {
        if (x <= xs[i + 1]) {
            double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
            return ys[i] + t * (ys[i + 1] - ys[i]);
        }
    }
    return ys[n - 1];
}

double liftHeightFromAngle(double angleDeg) { return interpTable(kHAngle, kHInch, kHN, angleDeg); }
double liftAngleFromHeight(double inches)   { return interpTable(kHInch, kHAngle, kHN, inches); }