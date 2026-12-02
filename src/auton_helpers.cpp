#include "auton_helpers.h"
#include "robot.h"
#include "lift.h"       // moveLiftSafe
#include "arm.h"        // moveArmAuton
#include <algorithm>    // std::clamp, std::min
#include <cmath>        // std::fmod, std::fabs
#include <cstdint>

void orbitGoal(double targetHeading, int dir, double ratio,
               double maxSpeed, double minSpeed,
               int timeoutMs, double push) {
    const double kP = 6;         // fast-side power per degree remaining
    const double kD = 6.0;       // brakes as the robot closes in
    const double dAlpha = 0.3;   // derivative filter: lower = smoother
    const double slew = 8;       // max change in output per 10 ms loop (soft start)
    const double tolDeg = 2.0;
    const int settleMs = 200;    // keeps pushing for this long after the sweep ends
    const int pushRampMs = 200;  // push fades in over this long (no lunge at the start)

    auto wrap180 = [](double a) {
        while (a > 180) a -= 360;
        while (a <= -180) a += 360;
        return a;
    };

    const double d = (dir >= 0) ? 1.0 : -1.0;

    // Convert the global target into "degrees still to rotate in direction d", 0..360.
    double lastTheta = chassis.getPose().theta;
    double sweepDeg = std::fmod(d * (targetHeading - lastTheta), 360.0);
    if (sweepDeg < 0) sweepDeg += 360.0;
    if (sweepDeg > 358.0) sweepDeg = 0;   // already facing it, don't go all the way around

    double swept = 0;                 // degrees rotated so far in the orbit direction
    double prevRem = sweepDeg, dFilt = 0, lastOut = 0;
    const uint32_t t0 = pros::millis();
    uint32_t inTolSince = 0;

    while (pros::millis() - t0 < (uint32_t)timeoutMs) {
        const double theta = chassis.getPose().theta;
        swept += d * wrap180(theta - lastTheta); // unwrapped, so sweeps over 180 work
        lastTheta = theta;
        const double rem = sweepDeg - swept;     // degrees remaining

        dFilt += dAlpha * ((rem - prevRem) - dFilt);
        prevRem = rem;

        // PID output = fast-side speed. dFilt is negative while closing in, so kD brakes.
        double out = std::clamp(kP * rem + kD * dFilt, -maxSpeed, maxSpeed);

        if (std::fabs(rem) > tolDeg) {
            inTolSince = 0;
            if (std::fabs(out) < minSpeed) out = (rem > 0 ? 1.0 : -1.0) * minSpeed;
        } else {
            out = 0;
            if (!inTolSince) inTolSince = pros::millis();
            if (pros::millis() - inTolSince > (uint32_t)settleMs) break;
        }

        out = std::clamp(out, lastOut - slew, lastOut + slew);
        lastOut = out;

        // Same ratio every loop, both sides always running together.
        double l, r;
        if (d > 0) { l = out; r = ratio * out; }
        else       { r = out; l = ratio * out; }

        // Constant forward push into the goal, equal on both sides, faded in at the start.
        const double pushNow = push * std::min(1.0, (double)(pros::millis() - t0) / pushRampMs);
        l = std::clamp(l + pushNow, -127.0, 127.0);
        r = std::clamp(r + pushNow, -127.0, 127.0);

        chassis.tank((int)l, (int)r, true);

        pros::delay(10);
    }
    chassis.tank(0, 0, true);
}

void pinGrab(double pos_x, double pos_y, PinGrabParams params) {
    chassis.turnToPoint(pos_x, pos_y, params.turn_timeout, {.forwards=false});
    chassis.moveToPoint(pos_x, pos_y, params.move_timeout, {.forwards=false, .minSpeed=params.min_speed, .earlyExitRange=params.slow_down_dist});
    chassis.moveToPoint(pos_x, pos_y, params.move_timeout, {.forwards=false, .maxSpeed=params.max_speed, .minSpeed=params.max_speed, .earlyExitRange=params.early_exit});
}

void reset() {
    moveLiftSafe(0);
    moveArmAuton(-90, 3000, false);   // starting a new arm move also cancels any pending lift trigger
}