#ifndef TOWER_CONTROL_H
#define TOWER_CONTROL_H

#include <stdint.h>

typedef enum {
    TOWER_SHOT_BUSY = 0,
    TOWER_SHOT_CONTINUE,
    TOWER_SHOT_OPPONENT
} TowerShotResult;

/* Own all tower detection, rearming, counters, and ball feeder state. */
void TowerControl_Init(void);
void TowerControl_TrackTapeGap(uint32_t now, const unsigned char tape[6]);
void TowerControl_UpdateTopEnable(unsigned char following, const unsigned char tape[6]);
unsigned char TowerControl_TryStartShot(uint32_t now);
TowerShotResult TowerControl_UpdateShot(uint32_t now, uint32_t *stepStart);
void TowerControl_CancelFeeder(void);
void TowerControl_OnBumperRecovery(uint32_t now);
unsigned char TowerControl_GetSkipEvent(void);

#endif
