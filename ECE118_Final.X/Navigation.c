/*
 * Runs tape search, line following, bumper recovery,
 * tower scoring, and opponent search.
 */

#include <xc.h>
#include "Motor.h"
#include "TapeSensor.h"
#include "Bumper.h"
#include "Navigation.h"
#include "ES_Framework.h"
#include "Servo.h"
#include "Opponent.h"
#include "LineFollowing.h"

#define LOST_TAPE_STRAIGHT_MS 1500u // Maximum duration of each slow search arc after a bumper escape.
#define BUMPER_SEARCH_PIVOT_MS 550u // Brief slow pivot to change the search heading instead of stopping permanently.
#define BOUNDARY_TRACK_CONFIRM_SAMPLES 10 // Require 100 ms of line contact before gentler boundary recovery.
#define BOUNDARY_RECENT_TURN_MS 300 // Prefer a corrective pivot when a corner is encountered again quickly.

#define TOWER_TARGET_COUNT       2u // Number of towers before opponent search
#define TIMER_INACTIVE           0u // Timer has not started
#define TOWER_REARM_MS        3000u // Time between tower shots
#define BANNER_CLEAR_MS        600u // Banner must disappear before detecting next tower
#define CORNER_CLEAR_SAMPLES     5u // Require leading middle and right clear for five samples.
#define SAMPLE_MS               10u // Navigation update interval
#define BALL_ROLL_MS          1000u // Wait for the ball to roll down the slide
#define FEED_ACTION_MS         300u // Time for opening or closing feeder
#define BOUNDARY_BACKUP_MS     180u // Move away from a detected boundary
#define BOUNDARY_EXTRA_PIVOT_MS 150u // Allow one short extension before holding still.
#define BOUNDARY_TURN_MS       400u // Maximum turn while checking FM/RM for alignment
#define BOUNDARY_WIDE_TURN_MS  325u // Maximum turn for sharp FR/RR boundary detection
#define BOUNDARY_WIDE_MIN_MS   110u // Minimum sharp turn before checking FM/RM
#define BOUNDARY_FORWARD_FIND_MS 350u // Slow straight travel after a turn, allowing the leading sensors to reach tape.



static MovementState movement = FIND_TAPE; // Current navigation state
static unsigned int bannerLowSince = TIMER_INACTIVE; // Confirm banner is no longer detected at the same tower
#define REVERSE_BUMPER_CLEAR_MS 180u // Minimum straight clearance before searching for tape.
static uint32_t bumperEscapeStartedAt;
static unsigned int stepStart; // Timer count
static unsigned int towerCount = 0; // Tower shots since the last direction change
static unsigned int lastTowerShotAt = 0; // Require the banner to clear before another shot
static unsigned char bannerArmed = 1; // Require the banner to clear before another shot
static unsigned char ballReleased = 0; // Ball not released
static unsigned char towerTopEnabled = 0; // TOP is allowed only after a confirmed tape acquisition.
static uint32_t towerAllClearSince = 0; // Beginning of uninterrupted all-zero tape readings.
static unsigned char towerAllClearActive = 0; // Avoid treating time zero as an invalid timestamp.
static uint32_t lostTapeSince = 0; // Start of an uninterrupted tape-free interval.
static unsigned char lostTapeActive = 0;
static unsigned char towerSkipEvent = 0; // Read-once simulator event; never controls navigation
/*
 * After a bumper escape, continue searching at the safe recovery speed.
 * Without this guard, LineFollowing() immediately uses DRIVE_PWM (800)
 * when no tape is present, even though BUMPED backed away at SLOW_PWM (600).
 * This flag limits blind travel and periodically adjusts heading without
 * disabling boundary priority, tape tracking, or the tower TOP gate.
 */
static unsigned char bumperSlowSearch = 0;
static uint32_t bumperSearchStart = 0; // Start of bounded, slow post-bumper tape reacquisition.
static unsigned char drivingInReverse = 0; // Current driving direction
static unsigned char boundaryTravelWasReverse = 0; // Driving direction before boundary recovery
static unsigned char boundaryWideContact = 0; // Indicates multiple sensors detected the boundary
static unsigned char tapeEverTracked = 0; // Latches after sustained, genuine line contact; never set by a recovery state alone
static unsigned char tapeTrackSamples = 0; // Counts consecutive leading-left/middle samples with the right edge clear
static unsigned char boundaryGentleRecovery = 0; // Use a slower, shorter pivot once the line has been reliably tracked
static unsigned char boundaryClearSamples = 0; // Counts consecutive readings with boundary sensors clear
static unsigned char boundaryForwardFind = 0; // Complete a boundary turn with a safe straight tape approach.
static uint32_t lastBoundaryTurnExit = 0; // Time when the previous boundary turn completed
static unsigned char previousTurnCompleted = 0; // True after the first completed boundary turn
static unsigned char boundaryEscapeStoppedByRearTape = 0; // Indicates the backup stopped because the rear sensor detected tape
static uint8_t navigationPriority;

/* Boundary recovery operates independently of motion-loop detection. */
/* Returns the driving direction for the simulator */
unsigned char Navigation_IsDrivingInReverse(void) {
    return drivingInReverse;
}

/* Returns the current navigation state for the simulator */
unsigned int Navigation_GetDiagnosticState(void) {
    return (unsigned int) movement;
}

/* Read-only diagnostic event for a tower intentionally skipped by the C controller. */
unsigned char Navigation_GetTowerSkipEvent(void) {
    unsigned char event = towerSkipEvent;
    towerSkipEvent = 0;
    return event;
}

unsigned char Navigation_EscapeStoppedByRearTape(void) {
    return boundaryEscapeStoppedByRearTape; // 1 = backup stopped by tape
}

static unsigned char TimePassed(unsigned int now, uint32_t milliseconds) {
    // Return 1 after the current movement step lasts long enough
    return (uint32_t) (now - stepStart) >= milliseconds;
}

/* Check FR when moving forward, RR when moving in reverse */
static unsigned char RightBoundaryDetected(const unsigned char onTape[6],
        unsigned char reverse) {
    return onTape[reverse ? 5 : 2] != 0u;
}

/* Take a wider turn if FR/RR and another leading sensor detect tape */
static unsigned char WideBoundaryContact(const unsigned char onTape[6],
        unsigned char reverse) {
    unsigned char leftOnTape = onTape[reverse ? 3 : 0];
    unsigned char middleOnTape = onTape[reverse ? 4 : 1];
    unsigned char rightOnTape = onTape[reverse ? 5 : 2];

    return rightOnTape && (middleOnTape || leftOnTape);
}

static void BoundaryBackAway(void) {
    // Drive forward if previously driving in reverse
    if (boundaryTravelWasReverse) {
        Motor_Forward(SLOW_PWM);
    } else {
        // Drive in reverse if previously driving forward
        Motor_Reverse(SLOW_PWM);
    }
}

/* Turn right after FR detection or left after RR detection. */
static void BoundaryTurnAwayFromBoundary(void);


/* Start boundary recovery and preserve the original driving direction */
static void StartBoundaryRecovery(uint32_t now,
        const unsigned char onTape[6]) {
    boundaryTravelWasReverse = drivingInReverse; // 1 = reverse, 0 = forward
    boundaryWideContact = WideBoundaryContact(onTape, drivingInReverse);
    // Once the robot has followed a real line, try a gentler pivot first.
    // Before first acquisition, retain the proven wide-contact turn/backup.
    // This decision is latched at entry and does not change mid-recovery.
    boundaryGentleRecovery = tapeEverTracked;
    boundaryClearSamples = 0;
    boundaryForwardFind = 0; // A new boundary event cancels the previous straight approach.
    boundaryEscapeStoppedByRearTape = 0;
    stepStart = now;
    Motor_Stop();
    // Pivot in place on wide tape or a quick recontact, in either direction.
    if (boundaryWideContact || (previousTurnCompleted &&
            (uint32_t)(now - lastBoundaryTurnExit) < BOUNDARY_RECENT_TURN_MS)) {
        movement = BOUNDARY_TURN;
        BoundaryTurnAwayFromBoundary();
    } else {
        // Back away for an isolated narrow boundary contact.
        movement = BOUNDARY_BACK_UP;
        BoundaryBackAway();
    }
}

/* Turn right after FR detection or left after RR detection */
static void BoundaryTurnAwayFromBoundary(void) {
    // Do not use the aggressive 600-PWM wide-contact pivot on a line that
    // has already been tracked: the previous test knocked the robot off it.
    unsigned int pwm = (boundaryWideContact && !boundaryGentleRecovery) ?
            SLOW_PWM : SNAIL_PWM;
    if (boundaryTravelWasReverse) {
        Motor_TurnLeft(pwm);
    } else {
        Motor_TurnRight(pwm);
    }
}

/*
 * TOP gating for crossings and line acquisition.
 *
 * Six zero tape readings for 150 ms indicate a possible gap/crossing.
 * Disable TOP in that case, but do not claim the gap is certainly a cross.
 * Re-enable TOP only when tape has returned and navigation is FOLLOW_TAPE.
 * A brief all-zero glitch must not disable tower detection.
 * This routine never changes the robot's movement state or motor output.
 */
#define TOWER_ALL_CLEAR_CONFIRM_MS 150

static void TrackTowerTapeGap(uint32_t now, const unsigned char tape[6]) {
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

static void UpdateTowerTopEnable(const unsigned char tape[6]) {
    // Only a tracked line permits tower detection; do not enable on empty tape.
    if (movement == FOLLOW_TAPE &&
            (tape[0] || tape[1] || tape[2] || tape[3] || tape[4] || tape[5])) {
        towerTopEnabled = 1;
    }
}

/* Feed one ball and update the tower count */
static void RunTower(unsigned int now) {
    Motor_Stop();

    // Close the feeder after giving one ball time to pass
    if (!ballReleased && TimePassed(now, FEED_ACTION_MS)) {
        Servo2_Close();
        ballReleased = 1u;
        stepStart = now;
    }

    // Wait for the ball to roll down the slide
    if (!ballReleased || !TimePassed(now, FEED_ACTION_MS + BALL_ROLL_MS)) {
        return;
    }

    towerCount++;
    // Reset for the next tower
    bannerArmed = 0u;
    ballReleased = 0u;

    // Search for opponent after two tower shots
    if (towerCount >= TOWER_TARGET_COUNT) {
        Opponent_EnableBeacon(1u);
        Opponent_StartSearch(now);
        movement = FIND_OPPONENT;
    } else {
        movement = FOLLOW_TAPE;
    }
}

static void UpdateNavigation(uint32_t now) {
    unsigned int readings[6];
    unsigned char onTape[6];
    unsigned char banner;

    // Stop the robot if the tape sensor readings are invalid
    if (TapeSensor_ReadValues(readings) != SUCCESS ||
            TapeSensor_CheckTape(readings, onTape) != SUCCESS) {
        Motor_Stop();
        return;
    }

    // Confirm any tape-free crossing before allowing another tower detection.
    // This is evaluated on every navigation sample, including recovery states.
    TrackTowerTapeGap(now, onTape);

    // Stop the robot after completing the run
    if (movement == DONE) {
        Motor_Stop();
        return;
    }

    // Re-enable TOP only when a FOLLOW_TAPE state has real tape beneath it.
    UpdateTowerTopEnable(onTape);

    // Ignore boundary tape during opponent search
    if (movement == FIND_OPPONENT) {
        Opponent_EnableBeacon(1u);
        OpponentStatus result = Opponent_Update(now);
        if (result == OPPONENT_FINISHED || result == OPPONENT_FAILED) {
            Motor_Stop();
            movement = DONE;
        }
        return; // Exit before checking the boundary sensors
    }

    if (movement == BUMPED) {
        unsigned char rearBoundary = RightBoundaryDetected(onTape,
                drivingInReverse);
        if (rearBoundary) {
            // A tape hit during bumper escape needs boundary recovery
            // while preserving the selected travel direction.
            StartBoundaryRecovery(now, onTape);
        } else {
            // Keep the original bounded bumper escape, but steer along tape
            // whenever the sensors leading in the escape direction can see it.
            // Previously RunBumperRecovery() commanded -600/-600 throughout,
            // allowing the robot to drift away from the line during backup.
            unsigned char leadingLeft = onTape[drivingInReverse ? 3 : 0];
            unsigned char leadingMiddle = onTape[drivingInReverse ? 4 : 1];
            unsigned char escapeFinished = RunBumperRecovery(now);

            if (leadingLeft || leadingMiddle) {
                // Use the existing mirrored line steering; do not modify
                // normal FOLLOW_TAPE control or the bumper escape timer.
                LineFollowing(onTape, drivingInReverse);
            }
            // Once the front bumper releases, let reverse search start sooner.
            // Tape detected during the backoff still gets immediate steering above.
            unsigned char reverseCleared = drivingInReverse && !Bumper_IsPressed() &&
                    (uint32_t)(now - bumperEscapeStartedAt) >= REVERSE_BUMPER_CLEAR_MS;
            if (escapeFinished || reverseCleared) {
                // Preserve confirmed tape tracking across the transition.
                // Resetting this unconditionally made the next navigation
                // sample behave like a fresh blind search (DRIVE_PWM=800).
                Set_TapeFound(leadingLeft || leadingMiddle);
                bumperSlowSearch = 1;
                bumperSearchStart = now; // Prevent the next FIND_TAPE tick from accelerating blindly.
                lostTapeActive = 0;
                movement = (leadingLeft || leadingMiddle) ? FOLLOW_TAPE : FIND_TAPE;
            }
        }
        return;
    }

    if (movement == BOUNDARY_BACK_UP) {
        unsigned char rearTape = RightBoundaryDetected(onTape,
                !boundaryTravelWasReverse);
        if (rearTape) {
            // An opposite-side boundary stops the backup and starts alignment.
            // Stop the backup without reversing again, and try normal alignment.
            boundaryEscapeStoppedByRearTape = 1;
            Motor_Stop();
            movement = BOUNDARY_TURN;
            boundaryClearSamples = 0;
            stepStart = now;
            BoundaryTurnAwayFromBoundary();
        } else if (TimePassed(now, BOUNDARY_BACKUP_MS)) {
            boundaryEscapeStoppedByRearTape = 0;
            Motor_Stop();
            movement = BOUNDARY_TURN;
            boundaryClearSamples = 0;
            stepStart = now;
            BoundaryTurnAwayFromBoundary();
        } else {
            BoundaryBackAway();
        }
        return;
    }

    if (movement == BOUNDARY_TURN) {
        if (Bumper_IsPressed() || Bumper_RearIsPressed()) {
            // Pause rotation during contact and require fresh alignment samples.
            boundaryClearSamples = 0;
            Motor_Stop();
            return;
        }
        // Use FM/RM and FR/RR to check alignment during the turn
        unsigned char leftOnTape = onTape[boundaryTravelWasReverse ? 3 : 0];
        unsigned char middleOnTape = onTape[boundaryTravelWasReverse ? 4 : 1];
        unsigned char rightBoundary = RightBoundaryDetected(onTape,
                boundaryTravelWasReverse);
        uint32_t maxMs = (boundaryWideContact && !boundaryGentleRecovery) ?
                BOUNDARY_WIDE_TURN_MS : BOUNDARY_TURN_MS;

        // Match reverse recovery in both directions: the leading middle
        // and right sensors must stay clear before translation resumes.
        unsigned char requiredSamples = CORNER_CLEAR_SAMPLES;
        unsigned char candidateTape = !middleOnTape;
        if (candidateTape && !rightBoundary) {
            if (boundaryClearSamples < requiredSamples) {
                boundaryClearSamples++;
            }
        } else {
            boundaryClearSamples = 0u;
        }

        // Let either end rotate through the same minimum pivot time.
        unsigned char captureReady = boundaryClearSamples >= requiredSamples &&
                TimePassed(now, BOUNDARY_WIDE_MIN_MS);
        if (captureReady || TimePassed(now, maxMs)) {
            unsigned char aligned = captureReady && leftOnTape;

            if (aligned && !rightBoundary) {
                // Only a stable, clear leading-side line counts as alignment.
                Motor_Stop();
                Set_TapeFound(1);
                movement = FOLLOW_TAPE;
                stepStart = now;
                lastBoundaryTurnExit = now;
                previousTurnCompleted = 1;
            } else {
                if (rightBoundary || boundaryClearSamples < CORNER_CLEAR_SAMPLES) {
                    // Give the sensors one short extra sweep. If they still
                    // block the exit, hold position and keep sampling them.
                    if (TimePassed(now, maxMs + BOUNDARY_EXTRA_PIVOT_MS)) {
                        Motor_Stop();
                    } else {
                        BoundaryTurnAwayFromBoundary();
                    }
                } else {
                    // The pivot has cleared FR/RR, but the leading sensors are
                    // not yet over the line. Approach straight at slow speed
                    // instead of immediately using FIND_TAPE's blind 800 PWM.
                    // Keep FIND_TAPE until FL/FM (or RL/RM in reverse) is seen.
                    Set_TapeFound(0);
                    movement = FIND_TAPE;
                    boundaryForwardFind = 1;
                    stepStart = now;
                    if (drivingInReverse) Motor_Reverse(SLOW_PWM);
                    else Motor_Forward(SLOW_PWM);
                    lastBoundaryTurnExit = now;
                    previousTurnCompleted = 1;
                }
            }
        } else {
            // Continue turning until clearance or timeout
            BoundaryTurnAwayFromBoundary();
        }
        return;
    }

    // Start boundary recovery when FR/RR detects tape
    if (RightBoundaryDetected(onTape, drivingInReverse)) {
        StartBoundaryRecovery(now, onTape);
        return;
    }

    if (movement == SHOOT_AT_TOWER) {
        RunTower(now);
        return;
    }

    // Before the first FOLLOW_TAPE state the robot is still crossing into
    // the arena. Ignore TOP during that phase; never count a starting banner.
    // After FOLLOW_TAPE has occurred, accept TOP without requiring FM/RM to
    // both be on tape. This avoids skipping a visible tower at a small angle.
    banner = TapeSensor_CheckBanner();

    if (!banner) {
        if (bannerLowSince == TIMER_INACTIVE) bannerLowSince = now;
        if (!bannerArmed &&
                (uint32_t)(now - lastTowerShotAt) >= TOWER_REARM_MS &&
                (uint32_t)(now - bannerLowSince) >= BANNER_CLEAR_MS) {
            bannerArmed = 1;
        }
    } else {
        bannerLowSince = TIMER_INACTIVE;
        if (towerTopEnabled && bannerArmed &&
                towerCount < TOWER_TARGET_COUNT &&
                !Bumper_IsPressed() && !Bumper_RearIsPressed()) {
            // TOP is sampled by C; one positive detection is sufficient.
            // Stop immediately so a short TOP pulse cannot be missed while
            // waiting for unrelated tape sensors to become aligned.
            bannerArmed = 0;
            Motor_Stop();
            Servo1_Open();
            Servo2_Open();
            ballReleased = 0;
            lastTowerShotAt = now;
            stepStart = now;
            movement = SHOOT_AT_TOWER;
            return;
        }
    }

    // Following a boundary turn, move STRAIGHT toward the line rather than
    // accelerating into blind FIND_TAPE or immediately turning again.
    // RightBoundaryDetected() above still has priority at every sample.
    if (boundaryForwardFind) {
        unsigned char leadingLeft = onTape[drivingInReverse ? 3 : 0];
        unsigned char leadingMiddle = onTape[drivingInReverse ? 4 : 1];
        if (leadingLeft || leadingMiddle) {
            // A real leading sensor now sees the line: switch to normal
            // line following, without falsely recording a tape capture.
            boundaryForwardFind = 0;
            Set_TapeFound(1);
        } else if (!TimePassed(now, BOUNDARY_FORWARD_FIND_MS)) {
            // Equal wheel speeds keep the approach straight and controlled.
            if (drivingInReverse) Motor_Reverse(SLOW_PWM);
            else Motor_Forward(SLOW_PWM);
            movement = FIND_TAPE;
            return;
        } else {
            // The line was not reached. Continue the existing bounded slow
            // search instead of accelerating indefinitely without tape.
            boundaryForwardFind = 0;
            bumperSlowSearch = 1;
            bumperSearchStart = now;
        }
    }

    // A bumper can leave all sensors off the tape. LineFollowing() would
    // otherwise immediately command DRIVE_PWM (800) because Set_TapeFound(0)
    // was applied at impact. Reacquire at low speed instead of driving
    // indefinitely along the same blind escape trajectory.
    if (bumperSlowSearch) {
        unsigned char leadingLeft = onTape[drivingInReverse ? 3 : 0];
        unsigned char leadingMiddle = onTape[drivingInReverse ? 4 : 1];
        if (leadingLeft || leadingMiddle) {
            // Normal tape tracking resumes as soon as the leading sensors
            // actually detect the line; no false FOLLOW_TAPE transition.
            bumperSlowSearch = 0;
            Set_TapeFound(1);
        } else {
            // Alternate short, slow travel arcs with a pivot. The old
            // timeout called Motor_Stop() forever while staying in FIND_TAPE.
            // This keeps actively searching without going back to blind
            // DRIVE_PWM (800) or repeating one endless straight trajectory.
            // The boundary check above retains priority on every sample.
            uint32_t elapsed = (uint32_t)(now - bumperSearchStart);
            uint32_t phaseLength = LOST_TAPE_STRAIGHT_MS + BUMPER_SEARCH_PIVOT_MS;
            uint32_t phase = elapsed % phaseLength;
            unsigned char alternate = ((elapsed / phaseLength) & 1u) != 0u;
            if (phase < LOST_TAPE_STRAIGHT_MS) {
                // Use existing 400/600 PWM for a slow curved search.
                // Swap wheel speeds on alternate sweeps to avoid repeatedly
                // driving along precisely the same heading.
                Motor_Direction(drivingInReverse ? REVERSE : FORWARD);
                Motor_SetLeftSpeed(alternate ? SLOW_PWM : SNAIL_PWM);
                Motor_SetRightSpeed(alternate ? SNAIL_PWM : SLOW_PWM);
            } else {
                // Change heading in place at SNAIL_PWM; this phase is
                // limited to 550 ms and cannot leave the motors at zero.
                if (alternate) Motor_TurnLeft(SNAIL_PWM);
                else Motor_TurnRight(SNAIL_PWM);
            }
            movement = FIND_TAPE;
            return;
        }
    }

    // Switch to FIND_TAPE if the line is lost, keep following otherwise
    movement = LineFollowing(onTape, drivingInReverse) ? FOLLOW_TAPE : FIND_TAPE;
}

/* ES_CheckEvents.c, detects bumper presses and posts events */
uint8_t CheckNavigationEvents(void) {
    static uint8_t bumperEventPending = 0u;
    if (Bumper_NewPress()) {
        bumperEventPending |= 1u;
    }
    if (Bumper_RearNewPress()) {
        bumperEventPending |= 2u;
    }
    if (bumperEventPending) {
        ES_Event event = {NAV_BUMPER_PRESSED, bumperEventPending};
        if (PostNavigation(event)) {
            bumperEventPending = 0u;
            return 1u;
        }
    }
    return 0u;
}

/* ES_Framework.c, queues the startup event for Navigation */
uint8_t InitNavigation(uint8_t priority) {
    navigationPriority = priority;

    return PostNavigation((ES_Event) {
        ES_INIT, 0u
    });
}

/* ES_Timers.c, sends timer events to Navigation queue */
uint8_t PostNavigation(ES_Event event) {
    return ES_PostToService(navigationPriority, event);
}

/* ES_Framework.c, handles startup, bumper events, and navigation updates */
ES_Event RunNavigation(ES_Event event) {

    // Initialize the 10 ms navigation timer
    if (event.EventType == ES_INIT) {
        movement = FIND_TAPE;
        drivingInReverse = 0;
        boundaryTravelWasReverse = 0;
        boundaryWideContact = 0;
        tapeEverTracked = 0;
        tapeTrackSamples = 0;
        boundaryGentleRecovery = 0;
        boundaryClearSamples = 0;
        boundaryForwardFind = 0;
        previousTurnCompleted = 0;
        lastBoundaryTurnExit = 0;
        boundaryEscapeStoppedByRearTape = 0;
        Set_TapeFound(0);
        towerCount = 0;
        lastTowerShotAt = 0;
        bannerArmed = 1;
        ballReleased = 0;
        towerTopEnabled = 0;
        bumperSlowSearch = 0;
        bumperSearchStart = 0;
        towerAllClearSince = 0;
        towerAllClearActive = 0;
        lostTapeSince = 0;
        lostTapeActive = 0;
        towerSkipEvent = 0;
        stepStart = ES_Timer_GetTime();
        bannerLowSince = TIMER_INACTIVE;
        ES_Timer_InitTimer(NAV_TIMER, SAMPLE_MS);

        // Handle bumper press event
    } else if (event.EventType == NAV_BUMPER_PRESSED) {
        unsigned char rearHit = (event.EventParam & 2) != 0;
        unsigned char frontHit = event.EventParam == 0 ||
                (event.EventParam & 1) != 0;
        uint32_t now = ES_Timer_GetTime();
        // A bumper edge is processed directly by normal recovery.
        if (movement == FIND_OPPONENT) {
            if (Opponent_IsBackingOff()) {
                if (rearHit) {
                    // While reversing, only the rear bumper can stop an opponent escape.
                    Motor_Stop();
                    Servo2_Close();
                    movement = DONE;
                }
            } else if (Opponent_IsApproaching() && frontHit) {
                // A front contact starts opponent backoff only during forward approach.
                Opponent_OnBumperPress(now);
            }
        } else if (movement == BUMPED) {
            // A new bumper press in the escape direction forces a reversal.
            if ((drivingInReverse && rearHit) ||
                    (!drivingInReverse && frontHit)) {
                drivingInReverse = !drivingInReverse;
                bumperEscapeStartedAt = now;
                StartBumperEscape(now, drivingInReverse);
            }
        } else if (movement == BOUNDARY_BACK_UP) {
            if ((boundaryTravelWasReverse && frontHit) ||
                    (!boundaryTravelWasReverse && rearHit)) {
                drivingInReverse = boundaryTravelWasReverse;
                movement = BUMPED;
                Set_TapeFound(0);
                bumperEscapeStartedAt = now;
                StartBumperEscape(now, drivingInReverse);
            }
        } else if (movement != DONE && movement != BOUNDARY_TURN &&
                ((frontHit && !drivingInReverse) ||
                (rearHit && drivingInReverse))) {
            // Normal bumper recovery.
            // Ignore the opposite bumper, including during BUMPED recovery.
            unsigned int boundaryReadings[6];
            unsigned char boundaryTape[6];
            if (TapeSensor_ReadValues(boundaryReadings) != SUCCESS ||
                    TapeSensor_CheckTape(boundaryReadings, boundaryTape) != SUCCESS) {
                Motor_Stop();
            } else if (RightBoundaryDetected(boundaryTape, drivingInReverse)) {
                StartBoundaryRecovery(now, boundaryTape);
            } else {
                Servo2_Close();
                ballReleased = 0;
                // The bumper in the travel direction reverses the next escape.
                drivingInReverse = rearHit ? 0 : 1;
                previousTurnCompleted = 0;
                lastBoundaryTurnExit = 0;
                Set_TapeFound(0);
                // Bumper recovery must NOT erase tower shots already made.
                // Resetting towerCount here kept the robot searching for towers
                // again instead of preserving progress toward the opponent.
                bannerArmed = 0;
                bannerLowSince = TIMER_INACTIVE;
                lastTowerShotAt = now;
                movement = BUMPED;
                boundaryForwardFind = 0;
                // A fresh bumper event starts a fresh bounded recovery search.
                bumperSlowSearch = 0;
                lostTapeActive = 0;
                bumperEscapeStartedAt = now;
                StartBumperEscape(now, drivingInReverse);
            }
        }

        // Update navigation every 10 ms and restart the timer
    } else if (event.EventType == ES_TIMEOUT &&
            event.EventParam == NAV_TIMER) {
        uint32_t now = ES_Timer_GetTime();
        // Process the regular navigation tick; bumper and boundary recovery remain active.
        UpdateNavigation(now);
        ES_Timer_InitTimer(NAV_TIMER, SAMPLE_MS);
    }

    /* No additional events to process */
    return (ES_Event) {
        ES_NO_EVENT, 0
    };
}
