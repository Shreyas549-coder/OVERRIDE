#include "aiv.h"
#include <cmath>
#include <cstdio>
#include <cstdint>
#include "pros/ai_vision.hpp"
#include "robot.h"
#include "config.h"


const int    AIV_YELLOW_SIG_ID   = 1;
const bool   AIV_SET_COLOR_IN_CODE = true;
const bool   AIV_USE_GAME_MODEL  = true;
const int    AIV_PIN_CLASS_ID    = 4;

// ---- geometry ----
const double AIV_CAMERA_OFFSET_LEFT_IN = -6.9;
const double AIV_PIN_WIDTH_IN    = 3.0;
const double AIV_IMAGE_WIDTH_PX  = 320.0;
const double AIV_IMAGE_CENTER_PX = AIV_IMAGE_WIDTH_PX / 2.0;

// ---- target selection ----
const double AIV_FIRST_WINDOW_PX = 120.0;
const double AIV_TRACK_WINDOW_PX = 60.0;
const double AIV_MIN_WIDTH_PX    = 6.0;

// ---- driving ----
const double AIV_DRIVE_SPEED     = 60;
const double AIV_KP              = 0.25;
const double AIV_STEER_MAX       = 35;
const double AIV_DEADBAND_PX     = 3.0;
const int    AIV_STEER_SIGN      = 1;
const double AIV_KH              = 2.0;

// ---- lost handling ----
const uint32_t AIV_LOST_CONFIRM_MS = 80;

// ---- speed control ----------------------------------------------------
double aivDriveSpeed = AIV_DRIVE_SPEED;
double aivSteerKp    = AIV_KP;
double aivSteerMax   = AIV_STEER_MAX;
const double AIV_DEFAULT_SPEED = -1;

void aivSetDriveSpeed(double speed) {
    speed = std::fabs(speed);
    if (speed > 127) speed = 127;
    aivDriveSpeed = speed;
}
double aivGetDriveSpeed() { return aivDriveSpeed; }

void aivSetSteering(double kp, double maxSteer) {
    aivSteerKp = std::fabs(kp);
    aivSteerMax = std::fabs(maxSteer);
}

void aivInit() {
    aivision.reset();
    aivision.enable_detection_types((AIV_USE_GAME_MODEL || AUTON_MODE == 5)
                                        ? pros::AivisionModeType::objects
                                        : pros::AivisionModeType::colors);
    if (!AIV_USE_GAME_MODEL && AIV_SET_COLOR_IN_CODE) {
        pros::AIVision::Color yellow = {.id = (uint8_t)AIV_YELLOW_SIG_ID,
                                        .red = 240, .green = 200, .blue = 20,
                                        .hue_range = 20, .saturation_range = 0.5};
        aivision.set_color(yellow);
    }
}

// ---- class id finder -------------------------------------------------
const int AIV_SEEN_MAX = 3;
AivSeen aivSeen[AIV_SEEN_MAX];
int aivSeenCount = 0;

void aivScanClasses() {
    auto objects = aivision.get_all_objects();
    AivSeen found[AIV_SEEN_MAX];
    int n = 0;

    for (auto& o : objects) {
        if (!pros::AIVision::is_type(o, pros::AivisionDetectType::object)) continue;

        AivSeen s;
        s.id    = (int)o.id;
        s.x     = (int)o.object.element.xoffset;
        s.w     = (int)o.object.element.width;
        s.h     = (int)o.object.element.height;
        s.score = (int)o.object.element.score;

        const int area = s.w * s.h;
        int pos = n;
        while (pos > 0 && found[pos - 1].w * found[pos - 1].h < area) pos--;
        if (pos >= AIV_SEEN_MAX) continue;

        const int last = (n < AIV_SEEN_MAX) ? n : AIV_SEEN_MAX - 1;
        for (int i = last; i > pos; i--) found[i] = found[i - 1];
        found[pos] = s;
        if (n < AIV_SEEN_MAX) n++;
    }

    for (int i = 0; i < n; i++) aivSeen[i] = found[i];
    aivSeenCount = n;
}

void aivPrintClasses() {
    auto objects = aivision.get_all_objects();
    for (auto& o : objects) {
        if (pros::AIVision::is_type(o, pros::AivisionDetectType::object)) {
            printf("class id %d  x %d w %d h %d\n", (int)o.id,
                   (int)o.object.element.xoffset, (int)o.object.element.width,
                   (int)o.object.element.height);
        }
    }
}

bool aivFindPin(double lastX, double windowPx, double& centerX, double& widthPx) {
    auto objects = aivision.get_all_objects();
    double bestArea = 0;
    bool found = false;

    for (auto& o : objects) {
        double x, w, h;

        if (AIV_USE_GAME_MODEL) {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::object)) continue;
            if ((int)o.id != AIV_PIN_CLASS_ID) continue;
            x = o.object.element.xoffset;
            w = o.object.element.width;
            h = o.object.element.height;
        } else {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::color)) continue;
            if ((int)o.id != AIV_YELLOW_SIG_ID) continue;
            x = o.object.color.xoffset;
            w = o.object.color.width;
            h = o.object.color.height;
        }

        if (w < AIV_MIN_WIDTH_PX) continue;

        const double cx = x + w / 2.0;
        if (std::fabs(cx - lastX) > windowPx) continue;

        const double area = w * h;
        if (area > bestArea) {
            bestArea = area;
            centerX = cx;
            widthPx = w;
            found = true;
        }
    }
    return found;
}

static double aivClamp(double v, double lim) {
    if (v > lim) return lim;
    if (v < -lim) return -lim;
    return v;
}

bool rotateUntilPinFound(double turnSpeed,
                         double maxRotationDeg,
                         int timeoutMs,
                         bool clockwise) {

    turnSpeed = std::fabs(turnSpeed);

    if (turnSpeed < 1.0) turnSpeed = 1.0;
    if (turnSpeed > 60.0) turnSpeed = 60.0;

    if (maxRotationDeg <= 0) maxRotationDeg = 360.0;
    if (timeoutMs <= 0) timeoutMs = 12000;

    chassis.cancelAllMotions();

    const double startRotation = imu.get_rotation();
    const uint32_t startTime = pros::millis();

    int consecutiveFrames = 0;
    const int REQUIRED_FRAMES = 3;

    const double direction = clockwise ? 1.0 : -1.0;

    while (true) {

        double centerX = 0;
        double widthPx = 0;

        bool pinDetected = aivFindPin(
            AIV_IMAGE_CENTER_PX,
            AIV_IMAGE_WIDTH_PX,
            centerX,
            widthPx
        );

        if (pinDetected) {
            consecutiveFrames++;
        } else {
            consecutiveFrames = 0;
        }

        if (consecutiveFrames >= REQUIRED_FRAMES) {

            leftMotors.brake();
            rightMotors.brake();

            return true;
        }

        uint32_t now = pros::millis();

        if (now - startTime >= (uint32_t)timeoutMs) {
            break;
        }

        double rotated = std::fabs(
            imu.get_rotation() - startRotation
        );

        if (rotated >= maxRotationDeg) {
            break;
        }

        leftMotors.move(direction * turnSpeed);
        rightMotors.move(-direction * turnSpeed);

        pros::delay(20);
    }

    leftMotors.brake();
    rightMotors.brake();

    return false;
}

AivEnd driveBackToPin(double maxDistanceIn, int timeoutMs,
                      double speed,
                      double lostDistanceIn, int lostTimeoutMs) {
    chassis.cancelAllMotions();

    double driveSpeed = (speed < 0) ? aivDriveSpeed : std::fabs(speed);
    if (driveSpeed > 127) driveSpeed = 127;

    const uint32_t start = pros::millis();
    const lemlib::Pose startPose = chassis.getPose();

    double lastX = AIV_IMAGE_CENTER_PX;
    double window = AIV_FIRST_WINDOW_PX;
    uint32_t lastSeen = start;

    bool locked = false;
    double lockHeading = 0;
    uint32_t lockStart = 0;
    lemlib::Pose lockPose = startPose;

    double turn = 0;
    AivEnd result = AivEnd::TIMEOUT;

    while (true) {
        const uint32_t now = pros::millis();

        if ((int)(now - start) >= timeoutMs) { result = AivEnd::TIMEOUT; break; }

        const lemlib::Pose pose = chassis.getPose();
        const double traveled = std::hypot(pose.x - startPose.x, pose.y - startPose.y);
        if (traveled >= maxDistanceIn) { result = AivEnd::MAX_DISTANCE; break; }

        if (!locked) {
            double cx = 0, wpx = 0;
            if (aivFindPin(lastX, window, cx, wpx)) {
                lastSeen = now;
                lastX = cx;
                window = AIV_TRACK_WINDOW_PX;

                const double pxPerIn = wpx / AIV_PIN_WIDTH_IN;
                const double targetX = AIV_IMAGE_CENTER_PX + AIV_CAMERA_OFFSET_LEFT_IN * pxPerIn;
                const double error = cx - targetX;

                if (std::fabs(error) < AIV_DEADBAND_PX) turn = 0;
                else turn = aivClamp(AIV_STEER_SIGN * aivSteerKp * error, aivSteerMax);
            }
            else if (now - lastSeen >= AIV_LOST_CONFIRM_MS) {
                locked = true;
                lockHeading = imu.get_rotation();
                lockStart = now;
                lockPose = pose;
            }
        }

        if (locked) {
            const double sinceLock = std::hypot(pose.x - lockPose.x, pose.y - lockPose.y);
            if (sinceLock >= lostDistanceIn || (int)(now - lockStart) >= lostTimeoutMs) {
                result = AivEnd::LOST_LIMIT;
                break;
            }
            turn = aivClamp(AIV_KH * (lockHeading - imu.get_rotation()), aivSteerMax);
        }

        double l = -driveSpeed + turn;
        double r = -driveSpeed - turn;
        if (l > 0) l = 0;
        if (r > 0) r = 0;
        leftMotors.move(l);
        rightMotors.move(r);

        pros::delay(10);
    }

    leftMotors.brake();
    rightMotors.brake();
    return result;
}

// ---- geometry for the angle calculation ----
const double AIV_HFOV_DEG       = 74.0;
const double AIV_FOCAL_PX       = (AIV_IMAGE_WIDTH_PX / 2.0) /
                                  std::tan(AIV_HFOV_DEG * 3.14159265358979 / 360.0);
const double AIV_CAMERA_BACK_IN = 7.0;

// ---- tuning ----
const double TRACK_DEADBAND_DEG  = 2.0;
const double TRACK_FULL_ERR_DEG  = 35.0;
const double TRACK_MIN_TURN      = 10.0;
const double TRACK_MAX_TURN      = 45.0;
const double TRACK_BEZ_C1        = 0.10;
const double TRACK_BEZ_C2        = 0.90;
const double TRACK_ACCEL         = 300.0;
const double TRACK_DECEL         = 1500.0;
const double TRACK_CCW_SCALE     = 2.5;
const double TRACK_VISION_LATENCY_MS = 100.0;
const double   TRACK_MEMORY_MS       = 2500.0;
const double   TRACK_MEMORY_MAX_TURN = 30.0;
const double   TRACK_EDGE_PX         = 3.0;

double aivTrackError   = 0;
double aivTrackTargetX = AIV_IMAGE_CENTER_PX;
double aivTrackTurn    = 0;
bool   aivTrackHasPin  = false;
bool   aivTrackUsingMemory = false;

static double   aivTrackLastX    = AIV_IMAGE_CENTER_PX;
static double   aivTrackDesired  = 0;
static uint32_t aivTrackLastSeen = 0;
static uint32_t aivTrackLastCall = 0;
static bool     aivTrackPrimed   = false;

static bool     aivFrameValid = false;
static double   aivFrameCx    = 0;
static double   aivFrameW     = 0;
static double   aivFrameErr   = 0;

static bool     aivTargetValid   = false;
static double   aivTargetHeading = 0;

static bool     aivGoodWValid = false;
static double   aivGoodW      = 0;

static const int TRACK_HIST_N = 64;
static double aivHistHeading[TRACK_HIST_N];
static double aivHistTime[TRACK_HIST_N];
static int    aivHistNext  = 0;
static int    aivHistCount = 0;

static void aivHistPush(uint32_t t, double heading) {
    aivHistTime[aivHistNext]    = (double)t;
    aivHistHeading[aivHistNext] = heading;
    aivHistNext = (aivHistNext + 1) % TRACK_HIST_N;
    if (aivHistCount < TRACK_HIST_N) aivHistCount++;
}

static double aivHeadingAt(double t, double fallback) {
    double best = fallback;
    double bestDiff = 1e18;
    for (int i = 0; i < aivHistCount; i++) {
        const double d = std::fabs(aivHistTime[i] - t);
        if (d < bestDiff) { bestDiff = d; best = aivHistHeading[i]; }
    }
    return best;
}

static double aivBezierEase(double t) {
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    const double u = 1.0 - t;
    return 3.0 * u * u * t * TRACK_BEZ_C1 + 3.0 * u * t * t * TRACK_BEZ_C2 + t * t * t;
}

void trackPinInPlaceReset() {
    aivTrackLastX    = AIV_IMAGE_CENTER_PX;
    aivTrackDesired  = 0;
    aivTrackLastSeen = pros::millis();
    aivTrackLastCall = pros::millis();
    aivTrackTurn     = 0;
    aivTrackError    = 0;
    aivTrackTargetX  = AIV_IMAGE_CENTER_PX;
    aivTrackHasPin   = false;
    aivTrackUsingMemory = false;
    aivFrameValid    = false;
    aivTargetValid   = false;
    aivGoodWValid    = false;
    aivHistNext      = 0;
    aivHistCount     = 0;
    aivTrackPrimed   = true;
}

bool trackPinInPlace() {
    if (!aivTrackPrimed) trackPinInPlaceReset();

    const uint32_t now = pros::millis();
    double dtMs = (double)(now - aivTrackLastCall);
    aivTrackLastCall = now;
    if (dtMs < 1.0) dtMs = 1.0;
    if (dtMs > 50.0) dtMs = 50.0;

    const double heading = imu.get_rotation();
    const bool imuOK = std::isfinite(heading);
    if (imuOK) aivHistPush(now, heading);

    double cx = 0, wpx = 0;
    if (aivFindPin(aivTrackLastX, AIV_IMAGE_WIDTH_PX, cx, wpx)) {
        aivTrackLastSeen = now;
        aivTrackLastX    = cx;
        aivTrackHasPin   = true;

        if (!aivFrameValid || cx != aivFrameCx || wpx != aivFrameW) {
            aivFrameCx    = cx;
            aivFrameW     = wpx;
            aivFrameValid = true;

            const double left  = cx - wpx / 2.0;
            const double right = cx + wpx / 2.0;
            const bool clipL = left  <= TRACK_EDGE_PX;
            const bool clipR = right >= AIV_IMAGE_WIDTH_PX - TRACK_EDGE_PX;

            double cxUse = cx;
            double wUse  = wpx;
            bool   trust = true;

            if (clipL != clipR) {
                if (aivGoodWValid) {
                    wUse  = aivGoodW;
                    cxUse = clipL ? right - wUse / 2.0 : left + wUse / 2.0;
                } else {
                    trust = false;
                }
            }
            else if (!clipL && !clipR) {
                aivGoodW = aivGoodWValid ? 0.7 * aivGoodW + 0.3 * wpx : wpx;
                aivGoodWValid = true;
            }

            double angleDeg;
            if (trust) {
                const double pxPerIn = wUse / AIV_PIN_WIDTH_IN;
                aivTrackTargetX = AIV_IMAGE_CENTER_PX + AIV_CAMERA_OFFSET_LEFT_IN * pxPerIn;

                const double xRelIn = (cxUse - AIV_IMAGE_CENTER_PX) / pxPerIn
- AIV_CAMERA_OFFSET_LEFT_IN;
                const double zRelIn = AIV_FOCAL_PX / pxPerIn + AIV_CAMERA_BACK_IN;
                angleDeg = std::atan2(xRelIn, zRelIn) * 180.0 / 3.14159265358979;
            } else {
                angleDeg = std::atan2(cx - AIV_IMAGE_CENTER_PX, AIV_FOCAL_PX)
- 180.0 / 3.14159265358979;
            }
            aivFrameErr = angleDeg;

            if (imuOK) {
                const double headingThen =
                    aivHeadingAt((double)now - TRACK_VISION_LATENCY_MS, heading);
                aivTargetHeading = headingThen + AIV_STEER_SIGN * angleDeg;
                aivTargetValid   = true;
            }
        }
    }
    else {
        if (now - aivTrackLastSeen >= AIV_LOST_CONFIRM_MS) {
            aivTrackHasPin = false;
            aivTrackLastX  = AIV_IMAGE_CENTER_PX;
        }
        if ((double)(now - aivTrackLastSeen) >= TRACK_MEMORY_MS) {
            aivTargetValid = false;
            aivGoodWValid  = false;
            aivFrameValid  = false;
        }
    }

    aivTrackUsingMemory = false;
    bool haveErr = false;
    double err = 0;
    if (imuOK && aivTargetValid) {
        err = AIV_STEER_SIGN * (aivTargetHeading - heading);
        haveErr = true;
        aivTrackUsingMemory = !aivTrackHasPin;
    }
    else if (!imuOK && aivTrackHasPin && aivFrameValid) {
        err = aivFrameErr;
        haveErr = true;
    }

    if (haveErr) {
        const double absErr = std::fabs(err);
        aivTrackError = err;

        if (absErr <= TRACK_DEADBAND_DEG) {
            aivTrackDesired = 0;
        }
        else {
            const double t = (absErr - TRACK_DEADBAND_DEG) /
                             (TRACK_FULL_ERR_DEG - TRACK_DEADBAND_DEG);
            double mag = TRACK_MIN_TURN +
                         (TRACK_MAX_TURN - TRACK_MIN_TURN) * aivBezierEase(t);
            if (aivTrackUsingMemory && mag > TRACK_MEMORY_MAX_TURN) mag = TRACK_MEMORY_MAX_TURN;

            const double dir = AIV_STEER_SIGN * (err > 0 ? 1.0 : -1.0);
            if (dir < 0) mag *= TRACK_CCW_SCALE;
            if (mag > 127.0) mag = 127.0;
            aivTrackDesired = dir * mag;
        }
    }
    else {
        aivTrackDesired = 0;
    }

    const bool slowing = (std::fabs(aivTrackDesired) < std::fabs(aivTrackTurn)) ||
                         (aivTrackDesired * aivTrackTurn < 0);
    const double accel = (aivTrackDesired < 0) ? TRACK_ACCEL * TRACK_CCW_SCALE : TRACK_ACCEL;
    const double maxStep = (slowing ? TRACK_DECEL : accel) * dtMs / 1000.0;
    double diff = aivTrackDesired - aivTrackTurn;
    if (diff >  maxStep) diff =  maxStep;
    if (diff < -maxStep) diff = -maxStep;
    aivTrackTurn += diff;

    leftMotors.move(aivTrackTurn);
    rightMotors.move(-aivTrackTurn);

    return aivTrackHasPin;
}