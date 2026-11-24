/* Tower detection and ball feeding; navigation owns the movement state. */
#include <xc.h>
#include "TowerControl.h"
#include "TapeSensor.h"
#include "Bumper.h"
#include "Motor.h"
#include "Servo.h"

#define TOWER_ALL_CLEAR_CONFIRM_MS 150u
#define TOWER_TARGET_COUNT 2u
#define TIMER_INACTIVE 0u
#define TOWER_REARM_MS 3000u
#define BANNER_CLEAR_MS 600u
#define BALL_ROLL_MS 1000u
#define FEED_ACTION_MS 300u

/* These variables belong to tower handling, not the navigation state machine. */
static uint32_t bannerLowSince = TIMER_INACTIVE;
static uint32_t towerCount = 0;
static uint32_t lastTowerShotAt = 0;
static unsigned char bannerArmed = 1;
static unsigned char ballReleased = 0;
static unsigned char towerTopEnabled = 0;
static uint32_t towerAllClearSince = 0;
static unsigned char towerAllClearActive = 0;
static unsigned char towerSkipEvent = 0;

void TowerControl_Init(void) {
    bannerLowSince = TIMER_INACTIVE;
    towerCount = 0;
    lastTowerShotAt = 0;
    bannerArmed = 1;
    ballReleased = 0;
    towerTopEnabled = 0;
    towerAllClearSince = 0;
    towerAllClearActive = 0;
    towerSkipEvent = 0;
}

unsigned char TowerControl_GetSkipEvent(void) {
    unsigned char event = towerSkipEvent;
    towerSkipEvent = 0;
    return event;
}

/* Disable TOP after 150 ms with all six tape sensors clear. */
void TowerControl_TrackTapeGap(uint32_t now, const unsigned char tape[6]) {
    unsigned char anyTape = tape[0] || tape[1] || tape[2] ||
                            tape[3] || tape[4] || tape[5];
    if (anyTape) {
        towerAllClearActive = 0;
        return;
    }
    if (!towerAllClearActive) {
        towerAllClearActive = 1;
        towerAllClearSince = now;
    } else if ((uint32_t)(now - towerAllClearSince) >= TOWER_ALL_CLEAR_CONFIRM_MS) {
        towerTopEnabled = 0;
    }
}

/* Re-arm TOP only while following tape after reacquisition. */
void TowerControl_UpdateTopEnable(unsigned char following, const unsigned char tape[6]) {
    if (following && (tape[0] || tape[1] || tape[2] ||
                      tape[3] || tape[4] || tape[5])) {
        towerTopEnabled = 1;
    }
}

/* Return 1 when a valid banner starts a feeder cycle. */
unsigned char TowerControl_TryStartShot(uint32_t now) {
    unsigned char banner = TapeSensor_CheckBanner();
    if (!banner) {
        if (bannerLowSince == TIMER_INACTIVE) bannerLowSince = now;
        if (!bannerArmed &&
                (uint32_t)(now - lastTowerShotAt) >= TOWER_REARM_MS &&
                (uint32_t)(now - bannerLowSince) >= BANNER_CLEAR_MS) {
            bannerArmed = 1;
        }
    } else {
        bannerLowSince = TIMER_INACTIVE;
        if (towerTopEnabled && bannerArmed && towerCount < TOWER_TARGET_COUNT &&
                !Bumper_IsPressed() && !Bumper_RearIsPressed()) {
            bannerArmed = 0;
            Motor_Stop();
            Servo1_Open();
            Servo2_Open();
            ballReleased = 0;
            lastTowerShotAt = now;
            return 1;
        }
    }
    return 0;
}

/* The caller's stepStart is shared with navigation to preserve shot timing. */
TowerShotResult TowerControl_UpdateShot(uint32_t now, uint32_t *stepStart) {
    Motor_Stop();
    if (!ballReleased && (uint32_t)(now - *stepStart) >= FEED_ACTION_MS) {
        Servo2_Close();
        ballReleased = 1u;
        *stepStart = now;
    }
    if (!ballReleased || (uint32_t)(now - *stepStart) < FEED_ACTION_MS + BALL_ROLL_MS) {
        return TOWER_SHOT_BUSY;
    }
    towerCount++;
    bannerArmed = 0u;
    ballReleased = 0u;
    return towerCount >= TOWER_TARGET_COUNT ? TOWER_SHOT_OPPONENT : TOWER_SHOT_CONTINUE;
}

void TowerControl_CancelFeeder(void) {
    ballReleased = 0;
}

/* Preserve shot count when a collision interrupts navigation. */
void TowerControl_OnBumperRecovery(uint32_t now) {
    bannerArmed = 0;
    bannerLowSince = TIMER_INACTIVE;
    lastTowerShotAt = now;
}
