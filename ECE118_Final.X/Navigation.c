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
 * This table applies to forward tape navigation, not opponent/shooting
 * states, disabled sensor groups, or a pressed front bumper.
 */
#include <xc.h>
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
static int fbRetreatForOpponent = 0; // This BACK_UP precedes opponent action
static uint32_t lostTapeSince = 0; // Time when the robot lost the tape
static uint32_t stepSince = 0; // Start time of current mode
static uint32_t lastRecoveryAt = 0; // Start of slower recovery search
static uint32_t lastTurnExitAt = 0; // Time of last completed boundary pivot
static uint32_t nextOpponentScanAt = 0; // Retry scans after towers
static uint8_t priority; // ES service priority
static RobotState state = FIND_TAPE; // Current global navigation mode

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
    nextOpponentScanAt = 0;
    reacquiringAfterTower = 0;
    reverseDrive = 0;
    bumperWasPressed = FrontBumper();
    state = FIND_TAPE;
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

    // Read only the tape sensors at the leading end
    TapeSensor_ReadDirection(reverseDrive, tape);

    banner = TapeSensor_CheckBanner() == TOP_DETECTED_LEVEL;

    // Handle a new front bumper press
    if (fb && !bumperWasPressed) {
        // Switch travel direction only when rear tape sensors are enabled
        reverseDrive = ENABLE_BACK_SENSORS ? !reverseDrive : 0;
        Motor_Stop();
        // Defer opponent handling until the tower finishes feeding
        recoverySearch = 0;
        recentlyTurned = 0;
        if (ENABLE_TOP_SENSOR && state == TOWER_SHOT) {
            // Log the bumper press and defer any remaining opponent action until tower feeding ends
            Logger_Send("BRANCH NAV 2: FB during tower shot\r\n");
            opponentPending = !opponentDone;
        } else if (!opponentDone) {
            // Back away before starting the opponent sequence
            fbRetreatForOpponent = 1;
            SetState(BOUNDARY_BACK_UP, now);
            stepSince = now;
        } else {
            // Resume the tape search after the opponent sequence is complete
            Logger_Send("BRANCH NAV 3: FB after opponent done\r\n");
            SetState(FIND_TAPE, now);
            stepSince = now;
        }
    }
    bumperWasPressed = fb;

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
            state != DONE && state != TOWER_SHOT && state != OPP_SHOT &&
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
    if (frontBenchActive && !left && !mid && !right) {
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