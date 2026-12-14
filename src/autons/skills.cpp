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
    reset();


    //! Scores pin 1
    pinGrab(23, 43, {.early_exit=6});
        //? Move Phase
        chassis.turnToPoint(22, 21, 500);
        armReleaseToBands();
        claw.move_voltage(3000);
        chassis.moveToPoint(22, 21, 1000);
        chassis.waitUntilDone();
        //? Descend Phase
        moveArmAuton(90, 3000, false);
        //! orbit manuever
        orbitGoal(-90, 1, -0.6, 100, 50,3000, 35);
        chassis.waitUntilDone();
        claw.move_voltage(-12000);


    //! Score pin 2
    chassis.setPose(0, 0, chassis.getPose().theta);
    chassis.moveToPoint(2.75, 0, 2500, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
    moveArmAuton(-90, 3000, false);
    pros::delay(350);
    claw.move_voltage(12000);
    chassis.moveToPoint(-1, 0, 1000);
    pros::delay(750);
    chassis.moveToPoint(8, 0, 3000, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
        //? Ascend Phase
        moveArmAuton(90, 3000, false);
        claw.move_voltage(3000);
        pros::delay(300);
        setLiftTarget(110);
        pros::delay(500);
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
    const double RAISE_HEIGHTS[5] = {0, 0, 110, 150, 210};
    const double LOWER_HEIGHTS[5] = {0, 0, 40, 110, 150};
    
    for (int i=3; i<=4; i++) {
        //! Return to Loader for pin i
        //* reinit pose
        chassis.setPose(0, 0, chassis.getPose().theta);
        //* move back + Reset
        chassis.moveToPoint(24, 0, 3000, {.forwards=false, .maxSpeed=80});
        chassis.waitUntil(4);
        reset();
        claw.move_voltage(12000);
        //* turn + grab pin
        chassis.turnToHeading(0, 700);
        moveArmAuton(-90, 3000, false);
        chassis.moveToPoint(25, -12, 3000, {.forwards=false, .minSpeed=80, .earlyExitRange=6});
        chassis.moveToPoint(25, -12, 3000, {.forwards=false, .maxSpeed=30});
        chassis.waitUntilDone();
        claw.move_voltage(3000);

        //! Score Pin i
        //* Exit loader + turn
        chassis.moveToPoint(25, 2, 3000, {.maxSpeed=80});
            //? Ascend Phase
            moveArmAuton(90, 3000, false);
            chassis.waitUntil(8);
            setLiftTarget(RAISE_HEIGHTS[i]);
            //? Move Phase
            chassis.turnToHeading(-90, 1000);
            chassis.moveToPoint(-5, 3, 1200, {.maxSpeed=80, .minSpeed=60, .earlyExitRange=24});
            chassis.moveToPoint(-5, 3, 1200, {.maxSpeed=60});
            chassis.waitUntil(16);
            //? Descend Phase
            setLiftTarget(LOWER_HEIGHTS[i]);
            waitUntilLift(LOWER_HEIGHTS[i]+5);
            pros::delay(200);
            claw.move_voltage(-12000);
            pros::delay(100);
    }

    //! return to loader for pin
    //* reinit pose
    chassis.setPose(0, 0, chassis.getPose().theta);
    //* move back + Reset
    chassis.moveToPoint(24, 0, 3000, {.forwards=false, .maxSpeed=80});
    chassis.waitUntil(4);
    reset();
    claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 1000);
    moveArmAuton(-90, 3000, false);
    chassis.moveToPoint(25, -12, 3000, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
    chassis.moveToPoint(25, -12, 3000, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
    
    //! head to goal 2 for reset + init score
    //* move back
    chassis.moveToPoint(25, 12, 3000, {.maxSpeed=80});
    armReleaseToBands();
    claw.move_voltage(3000);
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
    chassis.moveToPoint(26, 8, 1500, {.forwards=false, .maxSpeed=80});
    chassis.waitUntil(4);
    reset();
    claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 1000);
    moveArmAuton(-90, 3000, false);
    chassis.moveToPoint(26.5, -10, 1500, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
    chassis.moveToPoint(26.5, -10, 1500, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();

        //! Score Pin i
        //* move back
        chassis.moveToPoint(25, 12, 1500, {.maxSpeed=80});
        moveArmAuton(90, 3000, false);
        claw.move_voltage(3000);
        //? Move Phase
            chassis.waitUntil(8);
            setLiftTarget(RAISE_HEIGHTS[i]);
            chassis.turnToHeading(-45, 1000);
        chassis.moveToPoint(19, 20, 750, {.maxSpeed=80});
        chassis.waitUntil(6);
        //? Descend Phase
        setLiftTarget(LOWER_HEIGHTS[i]);
            pros::delay(300);
            claw.move_voltage(-12000);
            pros::delay(100);
    }


    //! Middle pin

    //! Return to loader
    //* reinit pose
        chassis.moveToPoint(27, 10, 3000, {.forwards=false, .maxSpeed=80});
    chassis.waitUntil(4);
    reset();
    claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 1000);
    moveArmAuton(-90, 3000, false);
    chassis.moveToPoint(27, -8, 1500, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
    chassis.moveToPoint(27, -8, 1500, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
    
    //! Move to toggle + toggle
    //* move to toggle + turn + move arm
    chassis.moveToPoint(28, 50, 5000);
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
        chassis.moveToPose(-26, 45, -135, 3000, {.lead=0.4});
        chassis.waitUntilDone();
        //? Descend Phase
        setLiftTarget(70);
        pros::delay(500);
        claw.move_voltage(-12000);
        pros::delay(300);
}