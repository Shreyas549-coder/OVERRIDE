#pragma once


void orbitGoal(double targetHeading, int dir, double ratio = -0.6,
                               double maxSpeed = 70, double minSpeed = 30,
                               int timeoutMs = 3000, double push = 28);
struct PinGrabParams {
    float min_speed = 80;
    float max_speed = 30;
    float slow_down_dist = 24;
    double turn_timeout = 1000;
    double move_timeout = 3000;
    float early_exit = 4;
};

void pinGrab(double pos_x, double pos_y, PinGrabParams params = {});

void reset();
