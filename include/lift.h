#pragma once
#include <cmath>

struct LiftPID {
   double kP, kI, kD;
   double windupRange;   // only integrate once the error is inside this
   double iLimit;        // hard cap on how much the I term may contribute

   double integral = 0;
   double lastAngle = 0;
   bool primed = false;

   LiftPID(double p, double i, double d, double windup, double iCap)
       : kP(p), kI(i), kD(d), windupRange(windup), iLimit(iCap) {}

   void reset(double angle) {
       integral = 0;
       lastAngle = angle;
       primed = true;
   }

   void clearIntegral() { integral = 0; }

   double update(double target, double angle) {
       if (!primed) reset(angle);

       double error = target - angle;

       if (std::fabs(error) < windupRange) integral += error;
       else integral = 0;

       if (kI > 0) {
           double cap = iLimit / kI;
           if (integral >  cap) integral =  cap;
           if (integral < -cap) integral = -cap;
       }

       double velocity = angle - lastAngle;   // lift degrees per 10 ms loop
       lastAngle = angle;

       return kP * error + kI * integral - kD * velocity;
   }
};

// ---- shared state (created in lift.cpp) ----
extern LiftPID  liftPID;
extern LiftPID  driverLiftPID;
extern LiftPID* activeLiftPID;

extern double liftTarget;
extern double liftLastOutput;
extern bool   liftPIDEnabled;
extern bool   liftAutonomousMode;
extern double liftTestHold;
extern const char* initStage;
extern double liftAngleNow;
extern bool   liftSensorOK;

// ---- constants other files read ----
const double LIFT_MIN    = 0.0;
const double LIFT_MAX    = 240.0;
const double LIFT_FF_MAX = 70;

// false = the angle <-> height table in lift.cpp is not measured yet, and the
// driver scoring sequence refuses to run.
const bool HEIGHT_TABLE_CALIBRATED = true;

// ---- core lift control ----
double getLiftAngle();
void   setLiftTarget(double angleDeg);
void   enableLiftPID();
void   liftTask();
double liftFF(double angle);
double liftMaxFFSlope();

// ---- helpers ----
// Blocks until the lift passes angleDeg (absolute lift degrees). Call it right
// AFTER setLiftTarget(). Returns false on timeout, bad sensor, or if the target
// never gets past angleDeg.
bool   waitUntilLift(double angleDeg, int timeoutMs = 3000);
bool   liftSettled();                      // within tolerance of the current target
void   moveLiftSafe(double target_deg);    // setLiftTarget() guarded by a mutex, for use from tasks

// ---- driver control copy of the lift PID ----
void   setDriverLiftTarget(double angleDeg);
void   enableDriverLiftPID();

// ---- lift degrees <-> height of the bottom of the pin, in inches ----
double liftHeightFromAngle(double angleDeg);
double liftAngleFromHeight(double inches);