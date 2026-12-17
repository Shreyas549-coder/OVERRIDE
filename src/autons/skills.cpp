#include "autons.h"
#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include "robot.h"
#include "auton_helpers.h"
#include "lift.h"
#include "arm.h"
#include <sys/_intsup.h>

void skills() {
    //! Lift specifications
    liftLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftAutonomousMode = true;
    enableLiftPID();

    //! initial pose + claw
    chassis.setPose(0, 0, 180);
    claw.move_voltage(12000);

    //! pulls toggle up
    setLiftTarget(145);
    chassis.moveToPoint(0, 8, 750, {.forwards=false, .minSpeed = 33});
    chassis.waitUntilDone();

    //! flips the toggle
    setLiftTarget(0);
    waitUntilLift(100);
    chassis.turnToHeading(0, 750, {.maxSpeed=60});
    chassis.moveToPoint(0, -4, 500, {.forwards = false, .minSpeed = 33, .earlyExitRange=3});
    chassis.moveToPoint(8, 20, 2000, {.minSpeed=80, .earlyExitRange=6});
    moveArmAuton(-90, 3000, false);
    setLiftTarget(0);


    //! Scores pin 1
    pinGrab(25, 42, {.early_exit=6});
        //? Move Phase
        chassis.turnToPoint(20, 21, 500);
        moveArmAuton(90, 3000, false);
        chassis.waitUntil(4);
        setLiftTarget(50);
        chassis.moveToPoint(20, 21, 1000);
        chassis.waitUntilDone();
        //? Descend Phase
        setLiftTarget(0);
        pros::delay(300);
        //! orbit manuever
        orbitGoal(-90, 1, -0.6, 100, 60,3000, 32);
        chassis.waitUntilDone();
        claw.move_voltage(-12000);


    //! Score pin 2
    chassis.setPose(0, 0, chassis.getPose().theta);
    chassis.moveToPoint(3, 0, 2500, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
    moveArmAuton(-90, 3000, false);
    pros::delay(400);
    claw.move_voltage(12000);
    chassis.moveToPoint(-1, 0, 1000);
    pros::delay(750);
    chassis.moveToPoint(8, 0, 3000, {.forwards=false, .maxSpeed=30});
    chassis.waitUntil(4);
        //? Ascend Phase
        moveArmAuton(90, 3000, false);
        chassis.waitUntilDone();
        pros::delay(500);
        setLiftTarget(110);
        pros::delay(300);
        //? Move Phase
        chassis.moveToPoint(-1, 0, 3000);
        chassis.waitUntil(1.75);
        //? Descend Phase
        setLiftTarget(50);
        pros::delay(1000);
        claw.move_voltage(-12000);
        pros::delay(500);

    //! Dont mess with index 0 its js there to make it easier for us to start list at 1
    //Todo double check lift heights
    const double RAISE_HEIGHTS[5] = {0, 90, 110, 150, 210};
    const double LOWER_HEIGHTS[5] = {0, 0, 70, 90, 150};
    
    for (int i=3; i<=4; i++) {
        //! Return to Loader for pin i
        //* reinit pose
        chassis.setPose(0, 0, chassis.getPose().theta);
        //* move back + Reset
        chassis.moveToPoint(24, 0, 3000, {.forwards=false, .maxSpeed=80});
        chassis.waitUntil(4);
        setLiftTarget(0);
        chassis.waitUntil(8);
        moveArmAuton(-90, 3000, false);
        claw.move_voltage(12000);
        //* turn + grab pin
        chassis.turnToHeading(0, 700);
        setLiftTarget(0);
        pros::delay(700);
        chassis.moveToPoint(25, -12, 3000, {.forwards=false, .minSpeed=80, .earlyExitRange=6});
        chassis.moveToPoint(25, -12, 3000, {.forwards=false, .maxSpeed=30});
        chassis.waitUntilDone();

        //! Score Pin i
        //* Exit loader + turn
        chassis.moveToPoint(25, -1, 3000, {.maxSpeed=80});
            //? Ascend Phase
            chassis.waitUntil(3);
            moveArmAuton(90, 3000, false);
            chassis.waitUntilDone();
            chassis.turnToHeading(-90, 1000);
            setLiftTarget(RAISE_HEIGHTS[i]);
            //? Move Phase
            
            chassis.moveToPoint(-5, -1, 1200, {.maxSpeed=80, .minSpeed=60, .earlyExitRange=24});
            chassis.moveToPoint(-5, -1, 1200, {.maxSpeed=60});
            chassis.waitUntil(19);
            //? Descend Phase
            setLiftTarget(LOWER_HEIGHTS[i]);
            waitUntilLift(LOWER_HEIGHTS[i]+5);
            pros::delay(200);
            claw.move_voltage(-12000);
            pros::delay(200);
    }

    //! return to loader for pin
    //* reinit pose
    chassis.setPose(0, 0, chassis.getPose().theta);
    //* move back + Reset
    chassis.moveToPoint(24, 0, 3000, {.forwards=false, .maxSpeed=80});
        chassis.waitUntil(4);
        setLiftTarget(0);
        chassis.waitUntil(8);
        moveArmAuton(-90, 3000, false);
        claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 700);
        setLiftTarget(0);
        pros::delay(700);
        chassis.moveToPoint(25, -12, 3000, {.forwards=false, .minSpeed=80, .earlyExitRange=6});
        chassis.moveToPoint(25, -12, 3000, {.forwards=false, .maxSpeed=30});
        chassis.waitUntilDone();
    
    //! head to goal 2 for reset + init score
    //* move back
    chassis.moveToPoint(25, 12, 3000, {.maxSpeed=80});
    armReleaseToBands();
        //? Move Phase
        chassis.turnToHeading(-45, 1000);
        //TODO currently 5 inches diaganolly
        chassis.moveToPoint(17, 20, 2000, {.maxSpeed=80});
        //? Descend Phase
        moveArmAuton(90);
        pros::delay(1300);
        claw.move_voltage(-12000);
        pros::delay(300);

    //! Goal 2 loop
    for (int i=2; i<=4; i++) {
        //! return to loader for pin i
    //* move back + Reset
    chassis.moveToPoint(24+i, 11, 1500, {.forwards=false, .maxSpeed=80});
    chassis.waitUntil(4);
        setLiftTarget(0);
        chassis.waitUntil(8);
        moveArmAuton(-90, 3000, false);
    claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 1000);
    pros::delay(200);
    chassis.moveToPoint(25.5+i, -10, 1500, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
    chassis.moveToPoint(25.5+i, -10, 1500, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();

        //! Score Pin i
        //* move back
        chassis.moveToPoint(28, 13, 1500, {.maxSpeed=80});
        chassis.waitUntil(3);
        moveArmAuton(90, 3000, false);
        //? Move Phase
            chassis.waitUntil(8);
            setLiftTarget(RAISE_HEIGHTS[i]);
            chassis.turnToHeading(-45, 1000);
        chassis.moveToPoint(20, 21, 750, {.maxSpeed=80});
        chassis.waitUntilDone();
        //? Descend Phase
        setLiftTarget(LOWER_HEIGHTS[i]);
            waitUntilLift(LOWER_HEIGHTS[i]);
            pros::delay(200);
            claw.move_voltage(-12000);
            pros::delay(200);
    }


    //! Middle pin

    //! Return to loader
    //* reinit pose
        chassis.moveToPoint(29, 11, 3000, {.forwards=false, .maxSpeed=80});
    chassis.waitUntil(4);
        setLiftTarget(0);
        chassis.waitUntil(8);
        moveArmAuton(-90, 3000, false);
    moveArmAuton(-90, 3000, false);
    claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 1000);
    chassis.moveToPoint(30, -10, 1500, {.forwards=false, .maxSpeed=60});
    chassis.waitUntilDone();
    
    //! Move to toggle + toggle
    //* move to toggle + turn + move arm
    chassis.moveToPoint(29, 50, 5000);
    claw.move_voltage(12000);
    moveArmAuton(90);
    chassis.turnToHeading(-90, 1000);
    //* toggle motion + move to goal + score
    chassis.moveToPoint(36, 50, 750, {.forwards=false});
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    chassis.moveToPose(-10, 62, -104, 1000, {.lead=0.4, .minSpeed=100, .earlyExitRange=7});
    chassis.waitUntil(4);
        //? Ascend Phase
        setLiftTarget(150);
        //? Move Phase
        chassis.moveToPose(-26, 45, -135, 2000, {.lead=0.4});
        chassis.waitUntilDone();
        //? Descend Phase
        setLiftTarget(30);
        pros::delay(500);
        claw.move_voltage(-12000);
        pros::delay(300);
}