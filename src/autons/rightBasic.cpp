#include "autons.h"
#include "robot.h"
#include "auton_helpers.h"
#include "lift.h"
#include "arm.h"

void rightBasic() {
    liftLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    liftAutonomousMode = true;
    enableLiftPID();


    chassis.setPose(0, 0, 180);
    claw.move_voltage(12000);


    // Toggle roller while the claw runs.
    setLiftTarget(145);
    chassis.moveToPoint(0, 8, 750, {.forwards=false, .minSpeed = 33});
    chassis.waitUntilDone();
    setLiftTarget(0);
    chassis.turnToHeading(0, 750, {.maxSpeed=60});
    chassis.moveToPoint(0, -7, 1500, {.forwards = false, .minSpeed = 33});
    pros::delay(1000);


    setLiftTarget(60);
    //chassis.moveToPose(-24, 12, -90, 3000, {.lead = 0.4, .maxSpeed = 60, .minSpeed = 30});

    chassis.moveToPoint(0, 15, 1000, {.maxSpeed = 60});
    chassis.turnToHeading(-90, 750);
    chassis.moveToPoint(-25, 15, 1000, {.maxSpeed = 60});

    moveArmAuton(90);
    chassis.waitUntilDone();
    setLiftTarget(0);
    pros::delay(750);
    claw.move_voltage(-12000);
}