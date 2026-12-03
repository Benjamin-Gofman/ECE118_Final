/* FRONT TAPE SENSOR DECISION TABLE (forward direction, bench test)
 *
 * FL FM FR  | State          | Left PWM | Right PWM
 * ----------+----------------+----------+----------
 *  0  0  0  | FIND_TAPE      | +800     | +800
 *  1  0  0  | FOLLOW_TAPE    | +500     | +600
 *  1  1  0  | FOLLOW_TAPE    | +600     | +600
 *  0  1  0  | FOLLOW_TAPE    | +600     | +500
 *  *  *  1  | BOUNDARY_TURN  | +600     | -600
 *
 * FR takes priority over FL and FM and starts a right pivot.
 * FL can interrupt bypass step 7 after the bumper check.
 */
#include <xc.h>

#define OPP_SHOT_TEST_PIVOT 0
#define OPP_SHOT_TEST_PIVOT_MS OPP_BYPASS_TURN_MS
#include <IO_Ports.h>
#include "Navigation.h"
#include "Motor.h"
#include "TapeSensor.h"
#include "Logger.h"
#include "Opponent.h"
#include "Tower.h"
#include "Servo.h"
#include "ES_Configure.h"
#include "ES_Framework.h"
#include "ES_Timers.h"
#include "BeaconDetector.h"

static int lastTrackLeft = 0, lastTrackMid = 1; // Last known tape tracking position
static int reverseDrive = 0; // 0=front leading, 1=rear leading
static int bumperWasPressed = 0; // Detect new FB presses only
static int clearSamples = 0; // Consecutive right-edge clear samples
static int recentlyTurned = 0; // Enable short reentry protection
static int reacquiringAfterTower;      // Use normal PWM until the tape is reacquired
static int recoverySearch = 0; // Search slowly after a failed turn
static int lostTapePending = 0; // Debounce brief gaps without losing tracking
static int runWasEnabled = 0; // Detect inferred OFF -> ON transition
static int opponentDone = 0; // Two opponent feed cycles have completed
static int opponentPending = 0; // FB arrived while a tower was firing
// Keep only state not already available from bypassRetry or Opponent_GetStatus
static int bypassRetry = 0;         // STEP 10-12 retry is active
static int bypassStepReported = 0;  // Last logged STEP, avoids duplicate messages
static int bypassSecondReached = 0; // STEP 9 reached, next FB is second-side contact
static uint32_t bumpBeaconSince;
static int bumpBeaconChecking;
static int beaconShotServoStarted;

static int fbRetreatForOpponent = 0; // This BACK_UP precedes opponent action
static uint32_t lostTapeSince = 0; // Time when the robot lost the tape
static uint32_t stepSince = 0; // Start time of current mode
static uint32_t lastRecoveryAt = 0; // Start of slower recovery search
static uint32_t lastTurnExitAt = 0; // Time of last completed boundary pivot
static uint32_t nextOpponentScanAt = 0; // Retry scans after towers
static uint8_t priority; // ES service priority
static RobotState state = FIND_TAPE; // Current global navigation mode
static int boundaryKnown = 0; // Boundary status for diagnostics
static int boundaryTurnsWithoutFind = 0; // Count boundary turns since the last FIND_TAPE

/* Report whether the next tape is marked as a boundary */
int Navigation_BoundaryKnown(void) {
    return boundaryKnown;
}

/* Read front bumpers only when enabled */
static int FrontBumper(void) {
    if (!ENABLE_BUMPER) return 0;
    return !FRONT_BUMPER_LEFT || !FRONT_BUMPER_RIGHT;
}

/* Set motor direction and speed from its signed PWM command */
static void SetPWM(int left, int right) {
    Motor_SetLeftDirection(left >= 0);
    Motor_SetRightDirection(right >= 0);
    Motor_SetLeftSpeed(left >= 0 ? left : -left);
    Motor_SetRightSpeed(right >= 0 ? right : -right);
}

/* Apply PWM relative to the current travel direction */
static void MoveAlong(int leftPWM, int rightPWM) {
    if (reverseDrive) SetPWM(-leftPWM, -rightPWM);
    else SetPWM(leftPWM, rightPWM);
}

/* Set the new navigation state, reset its timer, and clear-sample count */
static void SetState(RobotState next, uint32_t now) {
    if (state != next) {
        // Keep boundaryKnown unchanged after finishing a boundary turn
        // Two boundary turns without FIND_TAPE identify a boundary
        if (next == FIND_TAPE) {
            boundaryTurnsWithoutFind = 0;
        } else if (next == BOUNDARY_TURN) {
            if (boundaryTurnsWithoutFind < 2) ++boundaryTurnsWithoutFind;
            if (boundaryTurnsWithoutFind >= 2) boundaryKnown = 1;
        }
        if (next == FOLLOW_TAPE) {
            bypassRetry = bypassStepReported = bypassSecondReached = 0;
        }
        state = next;
        stepSince = now;
        clearSamples = 0;
    }
}

/* Reset navigation on a kill switch OFF-to-ON transition and keep UART running */
static void StartNewRun(uint32_t now) {
    Logger_Send("CALL StartNewRun()\r\n");
    Motor_Stop();
    if (ENABLE_BUMPER) Opponent_Cancel();
    if (ENABLE_TOP_SENSOR) Tower_Cancel();
    if (ENABLE_BUMPER) Opponent_Init();
    if (ENABLE_TOP_SENSOR) Tower_Init();
    opponentDone = 0;
    opponentPending = 0;
    fbRetreatForOpponent = 0;
    bypassRetry = bypassStepReported = bypassSecondReached = 0;
    Opponent_BypassCancel();
    Beacon_Reset(now);
    bumpBeaconChecking = 0;
    Logger_Send("STEP 1 FIND_TAPE / FOLLOW_TAPE\r\n");
    nextOpponentScanAt = 0;
    reacquiringAfterTower = 0;
    reverseDrive = 0;
    bumperWasPressed = FrontBumper();
    state = FIND_TAPE;
    boundaryKnown = 0;
    boundaryTurnsWithoutFind = 0;
    clearSamples = 0;
    stepSince = now;
    lastRecoveryAt = 0;
    lastTurnExitAt = 0;
    recentlyTurned = 0;
    recoverySearch = 0;
    lostTapePending = 0;
    lostTapeSince = 0;
    lastTrackLeft = 0;
    lastTrackMid = 1;
    Logger_Send("INIT\r\n");
}

/* Read sensors and update navigation, motor commands, and logging on each timer tick */
static void Tick(uint32_t now) {
#if BEACON_BENCH_TEST
    Motor_Stop();
    Beacon_Poll(now);
    Logger_Service(now);
    return;
#endif
    unsigned char tape[6] = {0}; // FL,FM,FR,RL,RM,RR: 1=black tape
    int fb = FrontBumper(); // Current front bumper status
    int left, mid, right; // Three sensors at leading end
    int banner; // Digital TOP sensor for tower detection
    int allowed;
    // Service UART and flash dumps before checking whether the run is enabled
    Logger_Service(now);
    allowed = Logger_RunEnabled(now); // Check whether the kill switch allows the run
    // Stop navigation and motors while the kill switch is OFF
    if (!allowed) {
        Logger_Send("BRANCH NAV 1: run disabled\r\n");
        if (runWasEnabled) {
            if (ENABLE_BUMPER) Opponent_Cancel();
            if (ENABLE_TOP_SENSOR) Tower_Cancel();
        }
        fbRetreatForOpponent = 0;
        if (ENABLE_FORWARD_SENSOR) Beacon_Stop();
        Motor_Stop();
        runWasEnabled = 0;
        Logger_Flush();
        return;
    }
    // Initialize only on a newly enabled run
    if (!runWasEnabled) {
        StartNewRun(now);
        runWasEnabled = 1;
        /* Begin navigation on the next tick */
        Logger_Flush();
        return;
    }

    // Keep the beacon test latched until the next run
    if (OPP_SHOT_TEST_PIVOT && state == OPP_BEACON_SHOT) {
        if (!fb && now - stepSince < OPP_SHOT_TEST_PIVOT_MS)
            Motor_TurnRight(SLOW_PWM);
        else
            Motor_Stop();
        TapeSensor_ReadDirection(reverseDrive, tape);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // FB is the highest-priority navigation input on every enabled tick
    // A fresh press cancels any active action and starts the 12-step bypass
    if (fb && !bumperWasPressed && state != OPP_BACK_UP) {
        bypassRetry = bypassSecondReached || state == OPP_BYPASS_2 ||
                state == OPP_BYPASS_3;
        if (ENABLE_FORWARD_SENSOR) Beacon_Stop();
        bumpBeaconChecking = 0;
        Logger_Send(bypassRetry ?
                "STEP 10 STATE=OPP_BYPASS_2 ACTION=FB=1 RETRY SECOND BYPASS\r\n" :
                "STEP 2 STATE=OPP_BYPASS_1 ACTION=START OPPONENT BYPASS FB=1\r\n");
        Logger_Send(bypassRetry ?
                "STEP 11 STATE=OPP_BACK_UP ACTION=REVERSE 400 ms\r\n" :
                "STEP 3 STATE=OPP_BACK_UP ACTION=REVERSE 400 ms\r\n");
        Opponent_BypassCancel();
        Opponent_Cancel();
        if (ENABLE_TOP_SENSOR && state == TOWER_SHOT) Tower_Cancel();
        if (state == OPP_BEACON_SHOT) Servo_CancelShot();
        opponentPending = 0;
        fbRetreatForOpponent = 0;
        bypassStepReported = 0;
        reverseDrive = 0;
        Motor_Stop();
        SetState(OPP_BACK_UP, now);
        bumperWasPressed = 1;
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }
    bumperWasPressed = fb;

    // Held FB must never allow forward motion or another state machine branch
    // The bounded 400-ms backup is the only permitted movement while pressed
    if (fb && state != OPP_BACK_UP) {
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Read only the tape sensors at the leading end after the FB priority check
    TapeSensor_ReadDirection(reverseDrive, tape);
    banner = TapeSensor_CheckBanner() == TOP_DETECTED_LEVEL;

    // Only FL can interrupt bypass step 7
    if (!reverseDrive && tape[0] &&
            (state == OPP_BYPASS_1 || state == OPP_BYPASS_2) &&
            Opponent_BypassStageNumber() == 7) {
        bypassRetry = bypassSecondReached = 0;
        Opponent_BypassCancel();
        bypassStepReported = 0;
        lostTapePending = 0;
        recoverySearch = 0;
        SetState(BOUNDARY_TURN, now);
        MoveAlong(NORMAL_PWM, -NORMAL_PWM);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    if (state == OPP_BACK_UP) {
        if (now - stepSince < OPP_BYPASS_REVERSE_MS) {
            Motor_Reverse(NORMAL_PWM);
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }

        Motor_Stop();
        if (fb) {
            if (bumpBeaconChecking) Beacon_Stop();
            bumpBeaconChecking = 0;
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }

        if (ENABLE_FORWARD_SENSOR && !opponentDone) {
            if (!bumpBeaconChecking) {
                Beacon_Start(now);
                bumpBeaconSince = now;
                bumpBeaconChecking = 1;
            }

            Beacon_Poll(now);
            if (Beacon_Present()) {
                Beacon_Stop();
                bumpBeaconChecking = 0;
                Logger_Send("OPPONENT SHOT: BEACON CONFIRMED AFTER BACKUP\r\n");
                beaconShotServoStarted = 0;
                SetState(OPP_BEACON_SHOT, now);
                Logger_Update(now, state, reverseDrive, fb, tape);
                return;
            }

            if (now - bumpBeaconSince < BEACON_ADC_TIMEOUT_MS) {
                Logger_Update(now, state, reverseDrive, fb, tape);
                return;
            }

            Beacon_Stop();
            bumpBeaconChecking = 0;
        }

        if (bypassRetry) {
            Opponent_StartBypassRetry(now);
            SetState(OPP_BYPASS_3, now);
        } else {
            Opponent_StartBypass(now);
            SetState(OPP_BYPASS_1, now);
        }
        bypassStepReported = 0;
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    if (state == OPP_BYPASS_1 || state == OPP_BYPASS_2 || state == OPP_BYPASS_3) {
        int step = Opponent_BypassStageNumber();
        if (step != 0 && step != bypassStepReported) {
            switch (step) {
                case 4: Logger_Send("STEP 4 STATE=OPP_BYPASS_1 ACTION=TURN RIGHT 90 deg\r\n"); break;
                case 5: Logger_Send("STEP 5 STATE=OPP_BYPASS_1 ACTION=FORWARD 700 ms / CHECK FB\r\n"); break;
                case 6: Logger_Send("STEP 6 STATE=OPP_BYPASS_1 ACTION=TURN LEFT 90 deg\r\n"); break;
                case 7: Logger_Send("STEP 7 STATE=OPP_BYPASS_1 ACTION=FORWARD 700 ms / CHECK FB / FL\r\n"); break;
                case 8: Logger_Send("STEP 8 STATE=OPP_BYPASS_2 ACTION=TURN LEFT 90 deg\r\n"); break;
                case 12: Logger_Send("STEP 12 STATE=OPP_BYPASS_3 ACTION=TURN RIGHT 90 deg THEN OPP_BYPASS_2\r\n"); break;
            }
            bypassStepReported = step;
        }
        OpponentResult result = Opponent_BypassUpdate(now);
        if (result == OPP_FINISHED) {
            Opponent_BypassCancel();
            if (opponentDone) {
                // Resume line tracking after a regular obstacle bypass
                bypassRetry = bypassSecondReached = 0;
                lostTapePending = recoverySearch = 0;
                reacquiringAfterTower = tape[2] || !(tape[0] || tape[1]);
                if (reacquiringAfterTower) {
                    SetState(FIND_TAPE, now);
                } else {
                    lastTrackLeft = tape[0];
                    lastTrackMid = tape[1];
                    SetState(FOLLOW_TAPE, now);
                }
                Logger_Send("STEP 9 ACTION=RESUME TAPE NAVIGATION\r\n");
            } else {
                // Allow another bumper contact before starting a fresh scan
                bypassSecondReached = 1;
                SetState(FIND_TAPE, now);
                nextOpponentScanAt = now + OPP_RETRY_MS;
                Logger_Send("STEP 9 STATE=FIND_TAPE ACTION=WAIT FOR FB / THEN SCAN 360\r\n");
            }
        } else if (result == OPP_NOT_FOUND) {
            Opponent_BypassCancel();
            SetState(FIND_TAPE, now);
        } else if (Opponent_BypassStageNumber() == 8 ||
                (Opponent_BypassStageNumber() == 7 && bypassRetry)) {
            SetState(OPP_BYPASS_2, now);
        } else if (Opponent_BypassStageNumber() == 12) {
            SetState(OPP_BYPASS_3, now);
        } else {
            SetState(OPP_BYPASS_1, now);
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    if (state == OPP_BEACON_SHOT) {
        if (!beaconShotServoStarted && now - stepSince < OPP_BYPASS_TURN_MS) {
            if (fb) Motor_Stop();
            else Motor_TurnRight(SLOW_PWM);
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
        if (!beaconShotServoStarted) {
            Motor_Stop();
            Servo_StartOpponentShot(now);
            beaconShotServoStarted = 1;
        }
        if (opponentDone && !fb && now - stepSince < OPP_BYPASS_TURN_MS) {
            SetPWM(-SLOW_PWM, SLOW_PWM);
        } else {
            Motor_Stop();
            if (opponentDone) {
                if (ENABLE_TOP_SENSOR && Tower_ShotsCompleted() >= TOWER_TARGET_COUNT)
                    SetState(DONE, now);
                else
                    SetState(FIND_TAPE, now);
            } else if (Servo_UpdateShot(now)) {
                Opponent_RecordCompletedShot();
                Logger_Send(Opponent_ShotsCompleted() < SHOT_COUNT ?
                    "OPPONENT SHOT 1/2 FEED CYCLE COMPLETE\r\n" :
                    "OPPONENT SHOT 2/2 FEED CYCLE COMPLETE\r\n");
                if (Opponent_ShotsCompleted() < SHOT_COUNT) {
                    Servo_StartOpponentShot(now);
                } else {
                    opponentDone = 1;
                    Opponent_ResetSides();
                    Beacon_Stop();
                    bypassSecondReached = 0;
                    stepSince = now;
                    Logger_Send("OPPONENT: TWO SHOTS COMPLETE, TURN LEFT\r\n");
                }
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Back away after the front bumper hits the opponent
    if (ENABLE_BUMPER && state == BOUNDARY_BACK_UP && fbRetreatForOpponent) {
        if (reverseDrive && tape[5]) {
            // Stop the retreat when the rear-right sensor sees tape
            Logger_Send("BRANCH NAV 4: rear right blocks retreat\r\n");
            Motor_Stop();
        } else {
            Motor_Reverse(NORMAL_PWM);
        }
        if ((now - stepSince) >= FB_RETREAT_MS) {
            Motor_Stop();
            fbRetreatForOpponent = 0;
            if (!ENABLE_FORWARD_SENSOR) {
                // Skip scan when the forward sensor is disabled
                Opponent_StartFeeding(now);
                SetState(OPP_SHOT, now);
            } else {
                // Scan 45 degrees left, then 90 degrees right
                Opponent_Start(now);
                SetState(OPP_SEARCH, now);
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Opponent.c uses the forward IR filter to find the opponent beacon, then runs the two-shot sequence
    if (ENABLE_BUMPER && (state == OPP_SEARCH || state == OPP_APPROACH || state == OPP_SHOT)) {
        OpponentResult result = Opponent_Update(now);
        if (OPP_SHOT_TEST_PIVOT && state == OPP_SEARCH &&
                (result == OPP_TARGET_FOUND || Beacon_Present())) {
            Motor_Stop();
            Opponent_Cancel();
            SetState(OPP_BEACON_SHOT, now);
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
        if (result == OPP_TARGET_FOUND) {
            SetState(OPP_APPROACH, now);
        } else if (result == OPP_SHOT_STARTED) {
            SetState(OPP_SHOT, now);
        } else if (result == OPP_FINISHED) {
            opponentDone = 1;
            Opponent_Disable();
            // Resume tape navigation in reverse when rear sensors are enabled
            reverseDrive = ENABLE_BACK_SENSORS ? 1 : 0;
            if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT) SetState(DONE, now);
            else SetState(FIND_TAPE, now);
        } else if (result == OPP_NOT_FOUND) {
            Opponent_Disable();
            if (Opponent_ShotsCompleted() >= 2) {
                // Exit timed out after two shots: keep searching for missing towers
                opponentDone = 1;
                reverseDrive = ENABLE_BACK_SENSORS ? 1 : 0;
                if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT) {
                    Motor_Stop();
                    SetState(DONE, now);
                } else {
                    SetState(FIND_TAPE, now);
                }
            } else {
                // Report the failed scan and schedule a retry
                Logger_Send("BRANCH NAV 5: scan failed, retry later\r\n");
                // Resume the tape search while waiting to retry
                nextOpponentScanAt = now + OPP_RETRY_MS;
                SetState(FIND_TAPE, now);
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Select the three leading-end tape sensor readings
    left = tape[reverseDrive ? 3 : 0];
    mid = tape[reverseDrive ? 4 : 1];
    right = tape[reverseDrive ? 5 : 2];

    // Stop for a new banner before tape handling can command another turn
    if (ENABLE_TOP_SENSOR) {
        int eligible = !fb && (state == BOUNDARY_TURN ||
                (state == FOLLOW_TAPE && !right && (left || mid)));
        TowerBannerResult result = Tower_Detect(now, banner, eligible);
        if (result != TOWER_BANNER_NONE) {
            if (result == TOWER_BANNER_CONFIRMED) {
                Tower_StartShot(now);
                SetState(TOWER_SHOT, now);
            } else {
                Motor_Stop();
            }
            Logger_Update(now, state, reverseDrive, fb, tape);
            return;
        }
    }

    // Apply front sensor priority
    int frontBenchActive = !reverseDrive &&
            state != BOUNDARY_TURN && state != BOUNDARY_BACK_UP &&
            state != DONE && state != TOWER_SHOT && state != OPP_SHOT &&
            state != OPP_BEACON_SHOT &&
            state != OPP_SEARCH && state != OPP_APPROACH;

    // FR=1 overrides tracking and immediately pivots right
    if (frontBenchActive && tape[2]) {
        lostTapePending = 0;
        recoverySearch = 0;
        SetState(BOUNDARY_TURN, now);
        MoveAlong(NORMAL_PWM, -NORMAL_PWM);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Use FAST_PWM when all three front sensors are clear
    if (frontBenchActive && state != FOLLOW_TAPE && !recoverySearch &&
            !left && !mid && !right) {
        recoverySearch = 0;
        lostTapePending = 0;
        SetState(FIND_TAPE, now);
        int searchPWM = reacquiringAfterTower ? NORMAL_PWM : FAST_PWM;
        MoveAlong(searchPWM, searchPWM);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Block forward drive while the front bumper is held and allow the robot to back away
    if (fb && !reverseDrive && !fbRetreatForOpponent &&
            state != OPP_SEARCH && state != OPP_APPROACH && state != OPP_SHOT) {
        Logger_Send("BRANCH NAV 6: held FB prevents forward movement\r\n");
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Keep the motors stopped after completing all objectives 
    if (state == DONE) {
        Motor_Stop();
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Tower.c controls the motors until the servo finishes releasing the ball
    if (ENABLE_TOP_SENSOR && state == TOWER_SHOT) {
        if (Tower_Update(now)) {
            if (Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && opponentDone) {
                SetState(DONE, now);
            } else if (ENABLE_FORWARD_SENSOR && ENABLE_BUMPER &&
                    Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && !opponentDone) {
                // Both towers are finished: pivot 360 in place before any forward drive
                // The existing Opponent SCAN finds the forward IR heading, then APPROACH drives
                opponentPending = 0;
                fbRetreatForOpponent = 0;
                reverseDrive = 0;
                Motor_Stop();
                Logger_Send("OPPONENT SEARCH: TOWER 2 COMPLETE, SCAN 360 IN PLACE\r\n");
                Opponent_StartAfterTowers(now);
                SetState(OPP_SEARCH, now);
            } else if (!opponentDone && opponentPending) {
                // Finish releasing the ball before backing away from the opponent
                Logger_Send("BRANCH NAV 7: deferred FB after tower feed\r\n");
                opponentPending = 0;
                fbRetreatForOpponent = 1;
                SetState(BOUNDARY_BACK_UP, now);
            } else {
                // Resume tracking when the leading sensors still see the line
                lostTapePending = 0;
                recoverySearch = 0;
                reacquiringAfterTower = right || !(left || mid);
                if (reacquiringAfterTower) {
                    SetState(FIND_TAPE, now);
                } else {
                    lastTrackLeft = left;
                    lastTrackMid = mid;
                    SetState(FOLLOW_TAPE, now);
                }
            }
        }
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // STEP 9 reached without another bumper hit: search for the opponent again
    // Bumper priority above this block still starts STEP 10 if an obstacle is hit
    if (ENABLE_FORWARD_SENSOR && ENABLE_BUMPER && !opponentDone &&
            Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && bypassSecondReached &&
            state == FIND_TAPE && !fb &&
            (int32_t)(now - nextOpponentScanAt) >= 0) {
        Motor_Stop();
        Logger_Send("OPPONENT SEARCH: NO FB AFTER STEP 9, SCAN 360 AGAIN\r\n");
        Opponent_StartAfterTowers(now);
        SetState(OPP_SEARCH, now);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Follow tape before starting or retrying an opponent search after both towers
    if (ENABLE_FORWARD_SENSOR && ENABLE_TOP_SENSOR && ENABLE_BUMPER &&
            Tower_ShotsCompleted() >= TOWER_TARGET_COUNT && !opponentDone &&
            (int32_t) (now - nextOpponentScanAt) >= 0 &&
            state == FOLLOW_TAPE && !right && (left || mid) &&
            (now - stepSince) >= OPP_RETRY_MS) {
        Logger_Send("BRANCH NAV 8: periodic full scan retry\r\n");
        Opponent_StartAfterTowers(now);
        SetState(OPP_SEARCH, now);
        Logger_Update(now, state, reverseDrive, fb, tape);
        return;
    }

    // Start boundary recovery when the leading right sensor sees tape
    if (state != BOUNDARY_BACK_UP && state != BOUNDARY_TURN && right) {
        Motor_Stop();
        recoverySearch = 0;
        // Turn again without backing up if the right sensor sees tape soon after a turn
        if (recentlyTurned && (now - lastTurnExitAt) < TURN_REENTRY_MS)
            SetState(BOUNDARY_TURN, now);
        else
            SetState(BOUNDARY_BACK_UP, now);
    }

    // Boundary recovery must finish before resuming normal line tracking
    if (state == BOUNDARY_BACK_UP) {
        // Back away
        MoveAlong(-NORMAL_PWM, -NORMAL_PWM);
        if ((now - stepSince) >= BACK_AWAY_MS) {
            Motor_Stop();
            SetState(BOUNDARY_TURN, now);
        }
        // Turn until the tape clearance or timeout conditions are met
    } else if (state == BOUNDARY_TURN) {
        // RIGHT pivot relative to travel, mirrored in reverse
        MoveAlong(NORMAL_PWM, -NORMAL_PWM);
        if (!right) {
            if (clearSamples < TURN_CLEAR_SAMPLES) ++clearSamples;
        } else clearSamples = 0;

        // End the turn early if the leading left or middle sensor sees tape and the right sensor stays clear
        if ((now - stepSince) >= TURN_MIN_MS &&
                clearSamples >= TURN_CLEAR_SAMPLES && (left || mid)) {
            Motor_Stop();
            recoverySearch = 0;
            lostTapePending = 0;
            lastTurnExitAt = now;
            recentlyTurned = 1;
            reacquiringAfterTower = 0;
            SetState(FOLLOW_TAPE, now);
        } else if ((now - stepSince) >= TURN_MAX_MS) {
            Motor_Stop();
            if (right) {
                // Back up again if the leading right sensor still sees tape
                SetState(BOUNDARY_BACK_UP, now);
            } else {
                // Start a short, slow search if the turn times out with the right sensor clear
                lastRecoveryAt = now;
                recoverySearch = 1;
                SetState(FIND_TAPE, now);
            }
        }
    } else if (right) {
        // Stop both motors if the leading right sensor detects boundary tape
        Motor_Stop();
    } else if (!left && !mid && state == FOLLOW_TAPE) {
        // Stay in FOLLOW_TAPE until tape loss is confirmed
        if (!lostTapePending) {
            lostTapePending = 1;
            lostTapeSince = now;
        }
        if ((now - lostTapeSince) < TAPE_LOSS_CONFIRM_MS) {
            if (lastTrackLeft && !lastTrackMid) MoveAlong(SLOW_PWM, NORMAL_PWM);
            else if (!lastTrackLeft && lastTrackMid) MoveAlong(NORMAL_PWM, SLOW_PWM);
            else MoveAlong(NORMAL_PWM, NORMAL_PWM);
        } else {
            lostTapePending = 0;
            recoverySearch = 1;
            lastRecoveryAt = now;
            SetState(FIND_TAPE, now);
            MoveAlong(NORMAL_PWM, NORMAL_PWM);
        }
    } else if (left || mid) {
        // Save the current tape readings and continue following the tape
        lostTapePending = 0;
        lastTrackLeft = left;
        lastTrackMid = mid;
        recoverySearch = 0;
        reacquiringAfterTower = 0;
        SetState(FOLLOW_TAPE, now);
        if (left && mid) {
            // Both sensors on tape: drive straight
            MoveAlong(NORMAL_PWM, NORMAL_PWM);
        } else if (left) {
            // Left-only tape: slow left wheel
            MoveAlong(SLOW_PWM, NORMAL_PWM);
        } else {
            // Middle-only tape: slow right wheel
            MoveAlong(NORMAL_PWM, SLOW_PWM);
        }
    } else {
        // Search for tape at normal or reduced speed after losing it
        lostTapePending = 0;
        SetState(FIND_TAPE, now);
        if (recoverySearch && (now - lastRecoveryAt) < SEARCH_SLOW_MS) {
            // Arc right during the short recovery search
            MoveAlong(NORMAL_PWM, SLOW_PWM);
        } else {
            recoverySearch = 0;
            MoveAlong(NORMAL_PWM, NORMAL_PWM);
        }
    }

    Logger_Update(now, state, reverseDrive, fb, tape);
}

/* Queue navigation events from ES_Timers.c or InitNavigation() */
uint8_t CheckNavigationEvents(void) {
    return 0;
}

/* Post an event to the navigation service */
uint8_t PostNavigation(ES_Event event) {
    return ES_PostToService(priority, event);
}

/* Set service priority and queue ES_INIT */
uint8_t InitNavigation(uint8_t p) {
    priority = p;

    return PostNavigation((ES_Event) {
        ES_INIT, 0
    });
}

/* Initialize navigation on ES_INIT and update it every 10 ms */
ES_Event RunNavigation(ES_Event event) {
    if (event.EventType == ES_INIT) {
        if (ENABLE_BUMPER) {
            FRONT_BUMPER_L_TRIS = 1;
            FRONT_BUMPER_R_TRIS = 1;
        }
        reverseDrive = 0;
        bumperWasPressed = FrontBumper(); // Save the startup bumper state to detect new presses
        state = FIND_TAPE;
        boundaryKnown = 0;
        reacquiringAfterTower = 0;
        clearSamples = 0;
        recoverySearch = 0;
        lostTapePending = 0;
        lastTrackLeft = 0;
        lastTrackMid = 1;
        fbRetreatForOpponent = 0;
        lastRecoveryAt = 0;
        lastTurnExitAt = 0;
        recentlyTurned = 0;
        stepSince = ES_Timer_GetTime();
        if (ENABLE_BUMPER || ENABLE_TOP_SENSOR) Servo_Init();
        if (ENABLE_BUMPER) Opponent_Init();
        if (ENABLE_TOP_SENSOR) Tower_Init();
        Logger_Init();
        if (ENABLE_FORWARD_SENSOR || BEACON_BENCH_TEST) Beacon_Init(stepSince);
#if BEACON_BENCH_TEST
        Logger_RawReply("V4 BENCH TEST: MOTORS STOPPED\r\n");
        Beacon_Start(stepSince);
#endif
        // Reset ON/OFF launch state
        runWasEnabled = 0;
        ES_Timer_InitTimer(NAV_TIMER, TICK_MS);
    } else if (event.EventType == ES_TIMEOUT && event.EventParam == NAV_TIMER) {
        Tick(ES_Timer_GetTime());
        ES_Timer_InitTimer(NAV_TIMER, TICK_MS);
    }

    return (ES_Event) {
        ES_NO_EVENT, 0
    };
}