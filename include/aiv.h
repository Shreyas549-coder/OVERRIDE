#pragma once
#include <cstdint>

extern const int AIV_YELLOW_SIG_ID;
extern const bool AIV_SET_COLOR_IN_CODE;
extern const bool AIV_USE_GAME_MODEL;
extern const int AIV_PIN_CLASS_ID;

// ---- geometry ----
extern const double AIV_CAMERA_OFFSET_LEFT_IN;
extern const double AIV_PIN_WIDTH_IN;
extern const double AIV_IMAGE_WIDTH_PX;
extern const double AIV_IMAGE_CENTER_PX;

// ---- target selection ----
extern const double AIV_FIRST_WINDOW_PX;
extern const double AIV_TRACK_WINDOW_PX;
extern const double AIV_MIN_WIDTH_PX;

// ---- driving ----
extern const double AIV_DRIVE_SPEED;
extern const double AIV_KP;
extern const double AIV_STEER_MAX;
extern const double AIV_DEADBAND_PX;
extern const int AIV_STEER_SIGN;
extern const double AIV_KH;

// ---- lost handling ----
extern const uint32_t AIV_LOST_CONFIRM_MS;

enum class AivEnd { LOST_LIMIT, MAX_DISTANCE, TIMEOUT };

// ---- speed control ----------------------------------------------------
extern double aivDriveSpeed;
extern double aivSteerKp;
extern double aivSteerMax;
extern const double AIV_DEFAULT_SPEED;

void aivSetDriveSpeed(double speed);
double aivGetDriveSpeed();
void aivSetSteering(double kp, double maxSteer);
void aivInit();

// ---- class id finder -------------------------------------------------
extern const int AIV_SEEN_MAX;
struct AivSeen { int id; int x; int w; int h; int score; };
extern AivSeen aivSeen[];
extern int aivSeenCount;

void aivScanClasses();
void aivPrintClasses();

bool rotateUntilPinFound(double turnSpeed = 25.0,
                         double maxRotationDeg = 360.0,
                         int timeoutMs = 12000,
                         bool clockwise = true);

AivEnd driveBackToPin(double maxDistanceIn, int timeoutMs,
                      double speed = AIV_DEFAULT_SPEED,
                      double lostDistanceIn = 6.0, int lostTimeoutMs = 400);

// ---- geometry for the angle calculation ----
extern const double AIV_HFOV_DEG;
extern const double AIV_FOCAL_PX;
extern const double AIV_CAMERA_BACK_IN;

// ---- tuning ----
extern const double TRACK_DEADBAND_DEG;
extern const double TRACK_FULL_ERR_DEG;
extern const double TRACK_MIN_TURN;
extern const double TRACK_MAX_TURN;
extern const double TRACK_BEZ_C1;
extern const double TRACK_BEZ_C2;
extern const double TRACK_ACCEL;
extern const double TRACK_DECEL;
extern const double TRACK_CCW_SCALE;
extern const double TRACK_VISION_LATENCY_MS;
extern const double TRACK_MEMORY_MS;
extern const double TRACK_MEMORY_MAX_TURN;
extern const double TRACK_EDGE_PX;

extern double aivTrackError;
extern double aivTrackTargetX;
extern double aivTrackTurn;
extern bool aivTrackHasPin;
extern bool aivTrackUsingMemory;

void trackPinInPlaceReset();
bool trackPinInPlace();
bool aivFindPin(double lastX, double windowPx, double& centerX, double& widthPx);