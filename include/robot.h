#pragma once
#include "api.h" // IWYU pragma: keep
#include "pros/ai_vision.hpp"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "pros/imu.hpp"
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"


extern pros::Controller controller;


extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;


extern pros::Motor liftLeft;
extern pros::Motor liftRight;
extern pros::Motor claw;
extern pros::Motor arm;

extern pros::IMU imu;
extern pros::AIVision aivision;
extern pros::Rotation verticalEnc;
extern pros::Rotation liftRot;

extern lemlib::Chassis chassis;

