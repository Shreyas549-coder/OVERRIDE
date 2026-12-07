#pragma once


void orbitGoal(double targetHeading, int dir, double ratio = -0.6,
                               double maxSpeed = 80, double minSpeed = 50,
                               int timeoutMs = 3500, double push = 30);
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
