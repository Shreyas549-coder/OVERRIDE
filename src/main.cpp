#include "main.h"
#include "robot.h"
#include "lift.h"
#include "aiv.h"
#include "screen.h"
#include "driver.h"
#include "autons.h"
#include "config.h"

void initialize() {
   // ORDER MATTERS HERE, and the old order is why the controller text stopped.
   // (keep the rest of your comment)
   startScreenTask();          // lcd::initialize() + the screen task, FIRST

   initStage = "motors";
   liftLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
   liftRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
   liftRot.reset_position();
   pros::Task liftTaskHandle(liftTask);

   arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
   arm.tare_position();

   initStage = "aivision";
   aivInit();

   initStage = "imu calib";
   chassis.calibrate();

   initStage = "done";
}
void disabled() {}
void competition_initialize() {}



void autonomous() {
#if AUTON_MODE == 0
    skills();
#elif AUTON_MODE == 1
    leftFull();
#elif AUTON_MODE == 2
    rightFull();
#elif AUTON_MODE == 3
    leftBasic();
#elif AUTON_MODE == 4
    rightBasic();
#elif AUTON_MODE == 5
    findYellowPin();
#elif AUTON_MODE == 6
    trackerDemo();
#endif
}

void opcontrol() {
    liftAutonomousMode = false;
    liftPIDEnabled = false;


    liftLeft.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    liftRight.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    arm.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    armCoast = false;

    // Carry the lift over from autonomous. The rotation sensor is only zeroed in
    // initialize(), so whatever height autonomous left the lift at is still the
    // reading here. Do NOT cut the motors to 0 V (the lift would let go), brake so
    // it holds that height, drop the auton PID, and sync the target to where it is.
    liftPIDEnabled = false;
    getLiftAngle();
    liftTarget = liftAngleNow;
    liftLeft.brake();
    liftRight.brake();

    seqState = SEQ_IDLE;
    bool r1Prev = false;

    while (true) {

        // ==========================================
        // DRIVE
        // ==========================================

        // During the backup after a release the sequence drives the wheels itself.
        if (seqState != SEQ_BACKUP) {
            chassis.tank(
                controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)
            );
        }

        // ==========================================
        // INPUTS (new_press polled every loop so no stale presses build up)
        // ==========================================

        const bool l1New = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L1);
        const bool r1New = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1);
        const bool l2New = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_L2);
        const bool r2New = controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2);

        const bool neutralShift  = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
        const bool allianceShift = controller.get_digital(pros::E_CONTROLLER_DIGITAL_B);
        const bool shifter = neutralShift || allianceShift;

        const bool xHeld    = controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
        const bool aHeld    = controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);
        const bool upHeld   = controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP);
        const bool leftHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_LEFT);
        const bool rightHeld = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
        const bool r1Held   = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        const bool l1Held   = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);

        // ==========================================
        // SCORING SEQUENCE START / UPDATE / CANCEL
        // ==========================================

        if (seqActive()) {
            if (xHeld || aHeld || upHeld || leftHeld) cancelSequence();
            else updateSequence();
        }
        else if (shifter) {
            int pin = -1;
            if (r1New) pin = 0;
            else if (r2New) pin = 1;
            else if (l1New) pin = 2;
            else if (l2New) pin = 3;
            if (pin >= 0) startSequence(neutralShift, pin);
        }
        else if (l1New) {
            // L1 on its own: quick reset, lift down and arm back, one button.
            startQuickReset();
        }

        // ==========================================
        // CLAW
        // ==========================================

        if (seqState == SEQ_RELEASE || seqState == SEQ_BACKUP) {
            claw.move_voltage(-12000);
        }
        else if (seqState == SEQ_RESET && !seqResetNow) {
            claw.brake();                       // resumes only once everything is down
        }
        else if (seqActive() || shifter) {
            claw.move_voltage(3000);
        }
        else if (r1Held) {
            claw.move_voltage(12000);
        }
        else if (rightHeld) {
            claw.move_voltage(-12000);
        }
        else {
            claw.move_voltage(3000);
        }

        // ==========================================
        // ARM AND LIFT (only when the sequence is not driving them)
        // ==========================================

        if (!seqActive()) {

            // --- R2 / L2 arm position moves (not while a shifter is held) ---
            if (!shifter && (r2New || l2New)) {
                setArmBrake(false);
                armMoveTarget = arm.get_position() + (r2New ? ARM_UP_ROT_EMPTY : ARM_UP_ROT_HELD);
                armMoveStart = pros::millis();
                lastArmDirection = 0;
                armMoveRunning = (arm.move_absolute(armMoveTarget, 200) == 1);
            }

            if (armMoveRunning) {
                if (xHeld || aHeld) {
                    armMoveRunning = false;      // manual override
                }
                else if (arm.get_position() >= armMoveTarget - 5.0) {
                    // Reached (or passed) the target. Stop and brake-hold right here.
                    // No voltage push, that is what kept it drifting past the target.
                    armMoveRunning = false;
                    lastArmDirection = 2;      // 2 = up, held by brake
                    setArmBrake(false);        // make sure brake mode is HOLD
                    arm.brake();
                }
                else if (pros::millis() - armMoveStart >= 4000) {
                    armMoveRunning = false;
                    lastArmDirection = 0;
                    arm.brake();
                }
            }

            // --- manual arm ---
            if (!armMoveRunning) {
                if (xHeld) {
                    setArmBrake(false);
                    arm.move_voltage(12000);
                    lastArmDirection = 1;
                }
                else if (aHeld) {
                    setArmBrake(false);
                    arm.move_voltage(-12000);
                    lastArmDirection = -1;
                }
                else if (!shifter && r1Held) {
                    // Claw is intaking. Arm up -> keep holding it up.
                    // Anything else (down or unknown) -> press it down.
                    setArmBrake(false);
                    if (lastArmDirection == 1) arm.move_voltage(2500);
                    else if (lastArmDirection == 2) arm.brake();   // R2/L2 moved it up, keep it held
                    else arm.move_voltage(-5000);   // raise toward -4000/-5000 if too weak
                }
                else if (r1Prev && !r1Held) {
                    // R1 let go: coast so the pin does not drag
                    setArmBrake(true);
                    arm.move_voltage(0);
                    lastArmDirection = 0;
                }
                else {
                    if (lastArmDirection == 1) arm.move_voltage(2500);
                    else if (lastArmDirection == -1) arm.move_voltage(-3000);
                    else arm.brake();       // coasts if R1 put the arm in coast
                }
            }

            // --- manual lift: UP / LEFT arrows ---
            liftPIDEnabled = false;
            liftLeft.set_current_limit(2500);
            liftRight.set_current_limit(2500);
            if (upHeld) {
                liftLeft.move_voltage(12000);
                liftRight.move_voltage(12000);
            }
            else if (leftHeld) {
                liftLeft.move_voltage(-4000);
                liftRight.move_voltage(-4000);
            }
            else {
                liftLeft.brake();
                liftRight.brake();
            }
        }

        r1Prev = r1Held && !shifter;

        pros::delay(10);
    }
}
