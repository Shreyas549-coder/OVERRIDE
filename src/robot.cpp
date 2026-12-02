#include "robot.h"


pros::Controller controller(pros::E_CONTROLLER_MASTER);


pros::MotorGroup leftMotors({-9, -8, -7}, pros::MotorGearset::green);
pros::MotorGroup rightMotors({19, 11, 17}, pros::MotorGearset::green);

pros::Motor liftLeft(-1);
pros::Motor liftRight(12);
pros::Motor claw(3);
pros::Motor arm(15);

pros::Imu imu(21);
pros::AIVision aivision(14);
pros::Rotation verticalEnc(-18);
pros::Rotation liftRot(13);


lemlib::TrackingWheel vertical(&verticalEnc, 2, -0.5);


lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, 14,
                             lemlib::Omniwheel::OLD_325, 333, 2);

lemlib::ControllerSettings linearController(7, 0, 50, 3, 1, 100, 3, 500, 10);


lemlib::ControllerSettings angularController(3.7, 0, 30, 3, 1, 100, 1.5, 500, 0);


lemlib::OdomSensors sensors(&vertical, nullptr, nullptr, nullptr, &imu);


lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);
lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);


lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors,
                       &throttleCurve, &steerCurve);

