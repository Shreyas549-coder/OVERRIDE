#include "autons.h"
#include "robot.h"
#include "auton_helpers.h"
#include "lift.h"
#include "arm.h"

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
    chassis.moveToPoint(8, 20, 2000, {.minSpeed=80, .earlyExitRange=60});
    reset();


    //! Scores pin 1
    pinGrab(30, 46.889, {.early_exit=6});
    claw.move_voltage(12000);
        //? Move Phase
        chassis.turnToPoint(24, 24, 1000);
        lemlib::Pose pin1(chassis.getPose().x, chassis.getPose().y);
        chassis.moveToPoint(24, 24, 2000);
        chassis.waitUntil((pin1.distance(lemlib::Pose(24, 24)))-4);
        //? Descend Phase
        moveArmAuton(90, 3000, false);
        //! orbit manuever
        chassis.cancelMotion();
        orbitGoal(-90, 1);
        chassis.waitUntilDone();
        claw.move_voltage(-12000);


    //! Score pin 2
    chassis.setPose(0, 0, -90);
    chassis.moveToPoint(2.25, 0, 3000, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
    claw.move_voltage(12000);
    moveArmAuton(-90, 3000, false);
    waitUntilArm(30, 1500);
    claw.brake();
    waitUntilArmDone();
    claw.move_voltage(12000);
    pinGrab(3, 0);
        //? Ascend Phase
        moveArmAuton(90, 3000, false);
        waitForArmAngle(30);
        setLiftTarget(50);
        waitUntilLift(30);
        //? Move Phase
        chassis.moveToPoint(0, 0, 3000);
        chassis.waitUntil(1.75);
        //? Descend Phase
        setLiftTarget(30);
        waitUntilLift(35);
        claw.move_voltage(-12000);
        pros::delay(300);
/*
    //! Dont mess with index 0 its js there to make it easier for us to start list at 1
    //Todo double check lift heights
    const double RAISE_HEIGHTS[5] = {0, 0, 70, 150, 210};
    const double LOWER_HEIGHTS[5] = {0, 0, 20, 110, 150};
    
    for (int i=3; i<=4; i++) {
        //! Return to Loader for pin i
        //* reinit pose
        chassis.setPose(0, 0, -90);
        //* move back + Reset
        chassis.moveToPoint(24, 0, 3000, {.forwards=false});
        chassis.waitUntil(4);
        reset();
        claw.move_voltage(12000);
        //* turn + grab pin
        chassis.turnToHeading(0, 1000);
        chassis.moveToPoint(25, 18, 3000, {.forwards=false, .minSpeed=80, .earlyExitRange=6});
        chassis.moveToPoint(25, 18, 3000, {.forwards=false, .maxSpeed=30});
        chassis.waitUntilDone();

        //! Score Pin i
        //* Exit loader + turn
        chassis.moveToPoint(24, 0, 3000);
        chassis.turnToHeading(-90, 1000);
            //? Ascend Phase
            moveArmAuton(90, 3000, false);
            waitForArmAngle(30);
            setLiftTarget(RAISE_HEIGHTS[i]);
            waitUntilLift(30);
            //? Move Phase
            chassis.moveToPoint(0, 0, 3000);
            chassis.waitUntil(22);
            //? Descend Phase
            setLiftTarget(LOWER_HEIGHTS[i]);
            waitUntilLift(LOWER_HEIGHTS[i]+5);
            claw.move_voltage(-12000);
            pros::delay(300);
    }

    //! return to loader for pin
    //* reinit pose
    chassis.setPose(0, 0, -90);
    //* move back + Reset
    chassis.moveToPoint(24, 0, 3000, {.forwards=false});
    chassis.waitUntil(4);
    reset();
    claw.move_voltage(12000);
    //* turn + grab pin
    chassis.turnToHeading(0, 1000);
    chassis.moveToPoint(25, 18, 3000, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
    chassis.moveToPoint(25, 18, 3000, {.forwards=false, .maxSpeed=30});
    chassis.waitUntilDone();
    
    //! head to goal 2 for reset + init score
    //* move back
    chassis.moveToPoint(25, 42, 3000);
        //? Move Phase
        chassis.turnToHeading(-45, 1000);
        //TODO currently 10 inches diaganolly
        chassis.moveToPoint(15, 52, 3000);
        //? Descend Phase
        moveArmAuton(90);
        waitUntilArmDone();
        claw.move_voltage(-12000);
        pros::delay(300);

    //! Goal 2 loop
    for (int i=2; i<=4; i++) {
        //! Return to Loader for pin i
        //* reinit pose
        chassis.setPose(0, 0, -45);
        //* move back + Reset
        //TODO currently 10in prob have to change
        chassis.moveToPoint(10, -10, 3000, {.forwards=false});
        chassis.waitUntil(4);
        reset();
        claw.move_voltage(12000);
        //* turn + grab pin
        chassis.turnToHeading(0, 1000);
        chassis.moveToPoint(10, -42, 3000, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
        chassis.moveToPoint(10, -42, 3000, {.forwards=false, .maxSpeed=30});
        chassis.waitUntilDone();

        //! Score Pin i
        //* Exit loader + turn
        chassis.moveToPoint(10, -10, 3000);
        chassis.turnToHeading(-45, 1000);
            //? Ascend Phase
            moveArmAuton(90, 3000, false);
            waitForArmAngle(30);
            setLiftTarget(RAISE_HEIGHTS[i]);
            waitUntilLift(30);
            //? Move Phase
            chassis.moveToPoint(0, 0, 3000);
            chassis.waitUntilDone();
            //? Descend Phase
            setLiftTarget(LOWER_HEIGHTS[i]);
            waitUntilLift(LOWER_HEIGHTS[i]+5);
            claw.move_voltage(-12000);
            pros::delay(300);
    }


    //! Middle pin

    //! Return to loader
    //* reinit pose
        chassis.setPose(0, 0, -45);
        //* move back + Reset
        //TODO currently 10in prob have to change
        chassis.moveToPoint(10, -10, 3000, {.forwards=false});
        chassis.waitUntil(4);
        reset();
        claw.move_voltage(12000);
        //* turn + grab pin
        chassis.turnToHeading(0, 1000);
        chassis.moveToPoint(10, -42, 3000, {.forwards=false, .minSpeed=127, .earlyExitRange=6});
        chassis.moveToPoint(10, -42, 3000, {.forwards=false, .maxSpeed=30});
    
    //! Move to toggle + toggle
    //* move to toggle + turn + move arm
    chassis.moveToPoint(10, 30, 5000);
    moveArmAuton(90);
    chassis.turnToHeading(-90, 1000);
    //* toggle motion + move to goal + score
    chassis.moveToPoint(20, 30, 2000, {.forwards=false});
    chassis.moveToPoint(-10, 30, 3000);
    chassis.turnToHeading(-120, 1000);
    chassis.moveToPoint(-48, 12, 3000);
    chassis.turnToHeading(-45, 1000);
        //? Ascend Phase
        setLiftTarget(150);
        //? Move Phase
        chassis.moveToPoint(-48, 24, 3000);
        //? Descend Phase
        setLiftTarget(110);
        while (!liftSettled()) {
            pros::delay(10);
        }
        claw.move_voltage(-12000);
        pros::delay(300);
        //* confirm by moving away from pin
    chassis.moveToPoint(-44, 8, 4000);
*/
}