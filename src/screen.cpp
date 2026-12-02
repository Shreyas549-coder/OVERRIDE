#include "screen.h"
#include "robot.h"      // chassis, arm
#include "config.h"     // AUTON_MODE
#include "lift.h"       // liftTarget, liftLastOutput, liftPIDEnabled, liftSensorOK,
                        // liftAngleNow, liftTestHold, initStage, liftMaxFFSlope, liftPID
#include "aiv.h"        // aivSeen, aivSeenCount, AIV_SEEN_MAX, AivSeen
#include "fmt/core.h"

void startScreenTask() {
   pros::lcd::initialize();

   // ONE task owns the brain screen, including all position and lift telemetry.
   pros::Task screenTask([]() {
   while (true) {
       // One snapshot of the same estimated pose used by autonomous navigation.
       // X/Y are inches relative to the origin set by chassis.setPose().
       const lemlib::Pose pose = chassis.getPose();
       // Keep these readings visible in every tuning mode.
// The finder needs its own screen layout; the competition modes and
// pin-tracking demo use the normal pose/lift layout.

#if AUTON_MODE == 5
       // Class id finder: lines 0-3 show what the AI Vision sensor sees.
       pros::lcd::set_text(0, fmt::format("AIV objects: {}  (finder mode)", aivSeenCount));
       for (int i = 0; i < AIV_SEEN_MAX; i++) {
           if (i < aivSeenCount) {
               const AivSeen s = aivSeen[i];
               pros::lcd::set_text(1 + i, fmt::format("class id {}  x {} w {} score {}",
                                                      s.id, s.x, s.w, s.score));
           } else {
               pros::lcd::set_text(1 + i, "");
           }
       }
#else
       pros::lcd::set_text(0, fmt::format("X: {:.2f} in", pose.x));
       pros::lcd::set_text(1, fmt::format("Y: {:.2f} in", pose.y));
       pros::lcd::set_text(2, fmt::format("Target Angle: {:.1f} deg", liftTarget));
       pros::lcd::set_text(3, fmt::format("Motor Command: {:.1f}", liftLastOutput));
#endif
       pros::lcd::set_text(4, fmt::format("PIDon: {}  Arm: {:.0f}",
                                       liftPIDEnabled ? 1 : 0, arm.get_position()));
       pros::lcd::set_text(5, fmt::format("Sen: {}", liftSensorOK ? "OK" : "BAD"));
       pros::lcd::set_text(6, fmt::format("Lift: {:.1f} deg  Hold: {:.0f}",
                                       liftAngleNow, liftTestHold));
       // FFslope must stay below kP or the loop has no stable equilibrium and
       // the lift runs to whichever end it is pointed at. Check this before
       // every step test.
       pros::lcd::print(7, "%s  FFsl %.2f/kP %.2f",
                        initStage, liftMaxFFSlope(), liftPID.kP);
       pros::delay(50);
   }
}, TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT * 2, "screen");
}