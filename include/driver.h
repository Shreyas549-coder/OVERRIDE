#pragma once
#include <cstdint>

// ---- arm position moves used by opcontrol (R2 / L2) ----
const double ARM_UP_ROT_EMPTY = 500;   // TODO: R2, arm up about 90 degrees, no pin
const double ARM_UP_ROT_HELD  = 500;   // TODO: L2, arm up about 90 degrees, holding a pin

// ---- shared driver arm state (the sequence and opcontrol both use it) ----
extern int      lastArmDirection;   // 1 = up push, 2 = up brake-hold, -1 = down hold, 0 = none
extern bool     armMoveRunning;     // R2 / L2 position move in progress
extern double   armMoveTarget;
extern uint32_t armMoveStart;
extern bool     armCoast;

void setArmBrake(bool coast);

// ---- scoring sequence ----
enum SeqState { SEQ_IDLE, SEQ_ARM_UP, SEQ_RAISE, SEQ_FLIP, SEQ_LOWER, SEQ_RELEASE, SEQ_BACKUP, SEQ_RESET };

extern SeqState seqState;
extern bool     seqResetNow;        // true = L1 quick reset is running

bool seqActive();                           // any sequence (including a reset) running
void startSequence(bool neutral, int pin);  // pin 0..3
void cancelSequence();
void startQuickReset();                     // L1: lift down and arm back at once
void updateSequence();                      // call every loop while seqActive()