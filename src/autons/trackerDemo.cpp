#include "autons.h"
#include "robot.h"
#include "aiv.h"
#include "lift.h"

void trackerDemo() {
    // ---- tuning (all of it, mode 4 only, nothing outside this branch) ----
    const int    TRK_SIG_ID        = AIV_YELLOW_SIG_ID;  // colour slot this demo programs
    const double TRK_MIN_W_PX      = 5.0;    // ignore yellow specks narrower than this
    const double TRK_MERGE_FACTOR  = 1.5;    // merge yellow boxes within this x the winner's width
    const double TRK_AIM_OFFSET_PX = 0.0;    // + moves the aim point right of image centre
    const int    TRK_SIGN          = 1;      // -1 if it turns away from the pin

    // Smoothing. The blob centre is low-pass filtered, and only when the camera
    // actually delivers a new frame (it runs ~30 fps while this loop runs at 100 Hz,
    // so the same frame is read about three times and must not count as three).
    const double TRK_FILTER        = 0.50;   // 0..1 per new frame. Lower = smoother but laggier.
    const int    TRK_ACQUIRE_FRAMES = 2;     // good frames needed before it will move at all

    // Hysteresis instead of one deadband: it starts turning at ENGAGE and does not
    // stop until the error falls to RELEASE. With a single threshold the command
    // chatters 0 / MIN_TURN / 0 while sitting on it.
    const double TRK_ENGAGE_PX     = 25.0;   // start turning when error exceeds this
    const double TRK_RELEASE_PX    = 12.0;   // keep turning until error drops below this
    // After it releases, stay stopped for this long and refuse to re-engage. This is
    // what stops it hunting: the robot needs time to actually come to rest, and the
    // camera needs time to deliver frames taken from a STOPPED robot. Without it the
    // loop re-engages on error measured while still coasting, overshoots the other
    // way, and never settles on a stationary pin.
    const uint32_t TRK_SETTLE_MS   = 400;

    // SPEED. History, so none of this gets re-broken:
    //   * kP 0.55 / max 80  -> far too fast, oscillated hard.
    //   * kP 0.07 / max 20 / MIN_TURN 7 / RELEASE 10 -> barely twitched and stopped.
    //     That was NOT lack of torque: the wheels did turn at 7, so stiction is
    //     below that. It stopped because RELEASE 10 px is only ~2.7 degrees, so the
    //     latch let go almost immediately.
    //   * kP 0.30 / max 50 / MIN_TURN 18 -> moved well but hunted around a
    //     stationary pin, because MIN_TURN 18 is a big enough command to coast past
    //     the pin during the camera's ~100 ms delay, then correct back for ever.
    // Hence: a LOW minimum command (little overshoot), a modest ceiling, and the
    // settle dwell above to break the hunt. Smoothness comes from the dwell and the
    // blink handling, not from starving the gains.
    //   Hunting on a still pin  -> raise TRK_SETTLE_MS, then TRK_RELEASE_PX.
    //   Barely moves / twitches -> raise TRK_MIN_TURN a little, and check that
    //                              TRK_RELEASE_PX is not so wide it quits early.
    //   Too slow to catch up    -> raise TRK_MAX_TURN first, TRK_KP only a little.
    // With ~100 ms of camera delay, too much TRK_KP always ends in a fast limit
    // cycle however smooth the slew limit is: that is the trap, not low speed.
    const double TRK_KP            = 0.16;   // move() units per pixel of error
    const double TRK_MIN_TURN      = 9.0;    // floor once engaged. Must beat stiction, but every unit
                                             // above it is overshoot on a stationary pin. The wheels
                                             // were seen moving at 7, so stiction is below that.
    const double TRK_MAX_TURN      = 25.0;   // clamp, same both directions
    const double TRK_SLEW_UP       = 2.5;    // max SPEED-UP per 10 ms loop (gentle starts)
    const double TRK_SLEW_DOWN     = 5.0;    // max SLOW-DOWN per 10 ms loop (quick to back off)

    // ---- what to do when the pin is not detected ----
    // A loose colour signature flickers, so a dropout is usually the detector
    // blinking, not the pin leaving. Reacting to a blink is what made it jitter:
    // every flicker past the old 150 ms threshold fired a sweep pulse.
    // So: coast down to a stop first, and only sweep after the pin has been gone a
    // long time AND was last seen near the edge of the image, i.e. it really did
    // leave the view. A pin that vanishes mid-image now produces no motion at all.
    const uint32_t TRK_HOLD_MS     = 500;    // blind period before it considers the pin gone
    const double TRK_HOLD_DECAY    = 0.98;   // command multiplier per loop while blind
    const double TRK_EDGE_PX       = 45.0;   // last seen this close to an edge = it left the view
    const uint32_t TRK_SWEEP_MS    = 1500;   // how long to creep after a pin that really left
    const double TRK_SWEEP_TURN    = 18.0;   // creep speed while searching

    chassis.cancelAllMotions();

    // Nothing here drives the lift. Leave it braked where it is rather than limp.
    liftAutonomousMode = false;
    liftPIDEnabled = false;
    liftLeft.brake();
    liftRight.brake();

    // aivInit() turned ON the AI game model, because AIV_USE_GAME_MODEL is true.
    // This demo wants colour blobs, so it switches the sensor over here. Only
    // AUTON_MODE 6 ever runs this, so the game model is left alone everywhere else.
    aivision.enable_detection_types(pros::AivisionModeType::colors);
    {
        // Loose on purpose. hue_range and saturation_range are the "margin of
        // error": widen them if the pin is missed, narrow them if the robot
        // chases something else yellow in the room (wood floor, a sign, a shirt).
        pros::AIVision::Color yellow = {.id = (uint8_t)TRK_SIG_ID,
                                        .red = 235, .green = 200, .blue = 40,
                                        .hue_range = 25, .saturation_range = 0.75};
        aivision.set_color(yellow);
    }
    pros::delay(100);   // let the signature take effect before the first read

    // Biggest yellow blob, with nearby yellow blobs merged into its bounding box.
    auto findYellow = [&](double& cxOut, double& wOut) -> bool {
        auto objects = aivision.get_all_objects();

        // pass 1: the biggest acceptable yellow box
        double bestL = 0, bestR = 0, bestArea = 0;
        bool found = false;
        for (auto& o : objects) {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::color)) continue;
            if ((int)o.id != TRK_SIG_ID) continue;
            const double w = o.object.color.width;
            const double h = o.object.color.height;
            if (w < TRK_MIN_W_PX) continue;
            const double area = w * h;
            if (area > bestArea) {
                bestArea = area;
                bestL = o.object.color.xoffset;
                bestR = bestL + w;
                found = true;
            }
        }
        if (!found) return false;

        // pass 2: swallow any yellow box close to the winner, so one pin split
        // into several boxes is treated as one pin
        const double reach = (bestR - bestL) * TRK_MERGE_FACTOR;
        double l = bestL, r = bestR;
        for (auto& o : objects) {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::color)) continue;
            if ((int)o.id != TRK_SIG_ID) continue;
            const double w = o.object.color.width;
            if (w < TRK_MIN_W_PX) continue;
            const double ol = o.object.color.xoffset;
            const double orr = ol + w;
            if (orr < bestL - reach || ol > bestR + reach) continue;
            if (ol  < l) l = ol;
            if (orr > r) r = orr;
        }

        cxOut = (l + r) / 2.0;
        wOut  = r - l;
        return true;
    };

    double   turn       = 0;   // command actually being applied, after the slew limit
    double   errF       = 0;   // filtered error, pixels, + = pin right of the aim point
    bool     haveErrF   = false;
    bool     turning    = false;   // hysteresis latch
    uint32_t releasedAt = 0;       // when the latch last released, for the settle dwell
    bool     everReleased = false;
    int      lastDir    = 1;   // which way the pin was last seen, for the search creep
    int      goodFrames = 0;
    double   lastRawCx  = -1, lastRawW = -1;   // to spot a genuinely new camera frame
    double   lastGoodCx = AIV_IMAGE_CENTER_PX; // where it was when last detected
    bool     everSeen   = false;
    uint32_t lastSeen   = pros::millis();
    uint32_t lastReport = 0;
    double   shownW     = 0;
    int      state      = 0;   // 0 none, 1 tracking, 2 coasting blind, 3 searching

    while (true) {
        const uint32_t now = pros::millis();
        double cx = 0, wpx = 0;
        double want = 0;
        const bool detected = findYellow(cx, wpx);

        if (detected) {
            lastSeen   = now;
            everSeen   = true;
            lastGoodCx = cx;
            shownW     = wpx;
            if (goodFrames < TRK_ACQUIRE_FRAMES) goodFrames++;

            // Filter only on a NEW frame, so reading the same frame three times
            // does not triple the filter's effect.
            const bool newFrame = (cx != lastRawCx) || (wpx != lastRawW);
            if (newFrame) {
                lastRawCx = cx;
                lastRawW  = wpx;
                const double errRaw = cx - (AIV_IMAGE_CENTER_PX + TRK_AIM_OFFSET_PX);
                if (!haveErrF) { errF = errRaw; haveErrF = true; }
                else           { errF += TRK_FILTER * (errRaw - errF); }
            }
        }

        if (detected && goodFrames >= TRK_ACQUIRE_FRAMES && haveErrF) {
            state = 1;
            const double absErr = std::fabs(errF);

            // Hysteresis latch: engage wide, release narrow, and after releasing
            // stay put for TRK_SETTLE_MS before any new engage is allowed.
            const bool settled = everReleased && (now - releasedAt < TRK_SETTLE_MS);
            if (!turning && absErr > TRK_ENGAGE_PX && !settled) turning = true;
            if ( turning && absErr < TRK_RELEASE_PX) {
                turning      = false;
                releasedAt   = now;
                everReleased = true;
            }

            if (!turning) {
                want = 0;
            } else {
                lastDir = (errF > 0) ? 1 : -1;
                double mag = TRK_MIN_TURN + TRK_KP * (absErr - TRK_RELEASE_PX);
                if (mag < TRK_MIN_TURN) mag = TRK_MIN_TURN;
                   if (mag > TRK_MAX_TURN) mag = TRK_MAX_TURN;
                 want = TRK_SIGN * lastDir * mag;
            }
        }
        else if (everSeen && now - lastSeen < TRK_HOLD_MS) {
            // Blind. Almost certainly the detector blinking. Coast smoothly down
            // toward a stop instead of holding a big command through blind time.
            state   = 2;
            turning = false;
            want    = turn * TRK_HOLD_DECAY;
            if (std::fabs(want) < 1.0) want = 0;
        }
        else if (everSeen && now - lastSeen < TRK_HOLD_MS + TRK_SWEEP_MS &&
                (lastGoodCx <= TRK_EDGE_PX ||
                lastGoodCx >= AIV_IMAGE_WIDTH_PX - TRK_EDGE_PX)) {
            // Gone a long time AND last seen at the edge, so it really did leave
            // the view. Creep the way it went to bring it back.
            state      = 3;
            turning    = false;
            goodFrames = 0;
            haveErrF   = false;
            want       = TRK_SIGN * lastDir * TRK_SWEEP_TURN;
        }
        else {
            // Gone, but it vanished mid-image: a detection failure, not a
            // departure. Stay still and wait for it to come back.
            state      = 0;
            turning    = false;
            goodFrames = 0;
            haveErrF   = false;
            want       = 0;
        }

        // Slew limit on the SIZE of the command, so it is identical for clockwise
        // and counter-clockwise. Gentle to speed up, quicker to back off.
        const bool reducing = (std::fabs(want) < std::fabs(turn)) || (want * turn < 0);
        const double step = reducing ? TRK_SLEW_DOWN : TRK_SLEW_UP;
        double diff = want - turn;
        if (diff >  step) diff =  step;
        if (diff < -step) diff = -step;
        turn += diff;

        // Pure rotation: equal and opposite, no forward component ever.
        leftMotors.move(turn);
        rightMotors.move(-turn);

        if (now - lastReport >= 250) {
            lastReport = now;
            if (state == 1) {
                controller.print(0, 0, "Pin e%d w%d    ", (int)errF, (int)shownW);
            } else if (state == 2) {
                controller.print(0, 0, "Pin: blink     ");
            } else if (state == 3) {
                controller.print(0, 0, "Pin: sweep %d  ", lastDir);
            } else {
                controller.print(0, 0, "Pin: none      ");
            }
        }

        pros::delay(10);
    }
}