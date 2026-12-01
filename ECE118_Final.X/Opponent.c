/* Single opponent implementation; exit behavior selected by ENABLE_BACK_SENSORS. */
// Search for the opponent and run the two-shot sequence
#include <xc.h>
#include <IO_Ports.h>
#include "Opponent.h"
#include "Logger.h"
#include "Motor.h"
#include "Servo.h"
#include "TapeSensor.h"
#include "ES_Configure.h"

static int enabled, samples, shots;  // Beam gate, hit count, shot count.
static int approachAfterScan;        // Require a new bumper contact after both towers.
static int lastWasTurning;           // Whether last tick commanded a rotation.
static int scanTurnActive;           // Current scan step is a rotation.
static int scanTurnCommanded;        // Require at least one actual motor update per turn pulse.
static int headingValid;             // Simulator provides measured YAW when available.
static int lastHeading;              // Previous simulator heading in 0.1 degree units.
static int headingTravel;            // Accumulated rightward turn in 0.1 degree units.
static int exitHeadingTravel;        // Distance traveled while leaving the boundary
static int exitHeadingValid;         // Indicates whether the exit heading is valid
static int rearTapeSamples;          // Number of consecutive rear tape detections
static int earlyScan;                // Short confirmation after FB; otherwise full scan.
static int scanLeg;                  // 0=left 45, 1=right 90 for early scan.
static uint32_t scanStepSince;       // Start time of the current scan step.
static uint32_t phaseSince;          // Start time of current opponent stage.
static uint32_t scanStartedAt;       // Time the latest opponent search began.
static uint32_t turningMs;           // Accumulated active rotation time (PIC32 estimate).
static uint32_t lastScanTick;        // Previous time used for rotation accounting.
static Phase phase;                  // Private opponent/feeder stage.

/* Turn toward the current scan leg: left first, then right. */
static void Opponent_PivotScan(void) {
    if (earlyScan && scanLeg == 0) {
        Motor_SetLeftDirection(REVERSE);
        Motor_SetRightDirection(FORWARD);
        Motor_Speed(SLOW_PWM);
    } else {
        Motor_TurnRight(SLOW_PWM);
    }
}

/* End a scan that did not confirm an opponent. */
static OpponentResult Opponent_FailScan(void) {
    /* Scan failure fallback: not seen because the tested scans did not exhaust detection; returns OPP_NOT_FOUND safely. */
    Logger_Send("BRANCH OPP 1: scan failed without target\r\n");
    Motor_Stop();
    lastWasTurning = 0;
    enabled = 0;
    phase = FAILED;
    return OPP_NOT_FOUND;
}

// Reset opponent state and configure the IR filter input
void Opponent_Init(void) {
    if (ENABLE_FORWARD_SENSOR) BEACON_TRIS = 1;
    enabled = samples = shots = approachAfterScan = 0;
    phaseSince = scanStartedAt = lastScanTick = turningMs = 0;
    headingValid = lastWasTurning = lastHeading = headingTravel = 0;
    exitHeadingTravel = exitHeadingValid = rearTapeSamples = 0;
    earlyScan = scanLeg = 0;
    phase = IDLE;
}

/* Disable the forward-beam gate. */
void Opponent_Disable(void) {
    enabled = 0;
}

/* Only Opponent_Update uses raw forward-beam detection. */
static int Opponent_Detected(void) {
    return ENABLE_FORWARD_SENSOR && enabled && (BEACON_INPUT != 0);
}

/* Return completed feed-cycle count. */
unsigned char Opponent_ShotsCompleted(void) {
    return shots;
}

// Stop motion and close both gates
void Opponent_Cancel(void) {
    Motor_Stop();
    Servo_CancelShot();
    enabled = samples = 0;
    phase = IDLE;
    approachAfterScan = 0;
    lastWasTurning = 0;
    scanTurnActive = 0;
    scanTurnCommanded = 0;
    exitHeadingTravel = exitHeadingValid = rearTapeSamples = 0;
}

/* Begin a fresh search after a front bumper hit. */
void Opponent_Start(uint32_t now) {
    Opponent_Cancel();
    enabled = 1;
    shots = 0;
    phaseSince = scanStartedAt = lastScanTick = now;
    turningMs = 0;
    lastWasTurning = headingValid = headingTravel = 0;
    scanTurnActive = 1;
    scanTurnCommanded = 0;
    scanStepSince = now;
    approachAfterScan = 0;
    earlyScan = 1;
    scanLeg = 0;
    phase = SCAN;
}

/* After both towers, scan 360 degrees to locate the opponent before approaching. */
void Opponent_StartAfterTowers(uint32_t now) {
    Opponent_Start(now);
    earlyScan = 0;  // Full initial search; short confirmation happens after FB.
    approachAfterScan = 1;
}

/* Start feeding only after the approach bumper and reverse retreat. */
void Opponent_StartFeeding(uint32_t now) {
    Motor_Stop();
    enabled = 0;
    samples = 0;
    lastWasTurning = 0;
    approachAfterScan = 0;
    phaseSince = now;
    phase = AIM_CONFIRMED;
}

/* Provide measured robot yaw to the simulator; not used by PIC32 hardware. */
void Opponent_SetHeadingTenths(int heading) {
    if (phase != SCAN && phase != EXIT_TURN) return;
    if (phase == EXIT_TURN && !exitHeadingValid) {
        lastHeading = heading;
        exitHeadingValid = 1;
        return;
    }
    if (phase == SCAN && !headingValid) {
        lastHeading = heading;
        headingValid = 1;
        return;
    }
    int delta = heading - lastHeading;
    while (delta > 1800) delta -= 3600; /* Handle +180 to -180 wrap. */
    while (delta < -1800) delta += 3600;
    lastHeading = heading;
    /* Simulator yaw increases on left pivots and decreases on right pivots. */
    if (phase == SCAN) {
        if (earlyScan && scanLeg == 0) {
            if (delta > 0) headingTravel += delta; /* Left turn. */
        } else if (delta < 0) {
            headingTravel -= delta;  // Right turn.
        }
    } else if (delta < 0) {
        exitHeadingTravel -= delta;
    }
}

/* Advance opponent search and feeding without delays. */
OpponentResult Opponent_Update(uint32_t now) {
    uint32_t elapsed = (now - phaseSince);
    Motor_Stop(); /* No linear motion while looking or feeding. */
    /* Each phase determines scanning, shooting, or exit behavior. */
    switch (phase) {
        case SCAN:
        {
            /* Account for active pivot time; the real PIC32 has no yaw sensor. */
            uint32_t dt = now - lastScanTick;
            if (lastWasTurning) turningMs += dt;
            lastScanTick = now;
            /* Require repeated beam hits while the robot is stationary. */
            if (Opponent_Detected()) {
                if (samples < OPP_CONFIRM_SAMPLES) ++samples;
            } else samples = 0;
            if (samples >= OPP_CONFIRM_SAMPLES) {
                lastWasTurning = 0;
                phaseSince = now;
                if (approachAfterScan) {
                    phase = APPROACH;
                    Motor_Stop();
                    return OPP_TARGET_FOUND;
                }
                phase = AIM_CONFIRMED;
                return OPP_BUSY;
            }
            /* After FB: confirm with 45 left, then 90 right. Simulator uses yaw; PIC32 uses active pivot time. / */
            if (earlyScan) {
                int targetAngle = scanLeg == 0 ? OPP_EARLY_LEFT_DEG10 : OPP_EARLY_RIGHT_DEG10;
                uint32_t targetTime = scanLeg == 0 ? OPP_EARLY_LEFT_MS : OPP_EARLY_RIGHT_MS;
                if ((headingValid && headingTravel >= targetAngle) ||
                        (!headingValid && turningMs >= targetTime)) {
                    if (scanLeg == 0) {
                        /* Early scan completes 45-degree left leg: not seen because target detection ended the scan early; switches to the right leg. */
                        Logger_Send("BRANCH OPP 2: short scan left done, start right\r\n");
                        /* Change direction after the 45-degree left leg. */
                        scanLeg = 1;
                        headingTravel = 0;
                        turningMs = 0;
                        lastScanTick = now;
                        lastWasTurning = 0;
                        scanTurnActive = 1;
                        scanTurnCommanded = 0;
                        scanStepSince = now;
                        Motor_Stop();
                        return OPP_BUSY;
                    }
                    /* Early scan completes 90-degree right leg without target: not seen because target was found early; ends an unsuccessful short scan. */
                    Logger_Send("BRANCH OPP 3: short scan right finished no target\r\n");
                    return Opponent_FailScan();
                }
            } else if ((headingValid && headingTravel >= 3600) ||
                    (!headingValid && turningMs >= OPP_FULL_TURN_MS)) {
                /* Full 360-degree scan without target: not seen because no complete target-free sweep occurred; exits a fruitless full scan. */
                Logger_Send("BRANCH OPP 4: full 360 finished no target\r\n");
                return Opponent_FailScan();
            }
            /* Absolute safety timeout for a stalled sensor or scan. */
            if (now - scanStartedAt >= OPP_SCAN_SAFETY_MS) {
                /* Scan safety timeout: not seen because scans finished before the deadline; prevents an indefinitely stalled scan. */
                Logger_Send("BRANCH OPP 5: scan safety timeout\r\n");
                return Opponent_FailScan();
            }
            /* Start the 40 ms pulse when we ACTUALLY command the motors. */
            if (scanTurnActive) {
                if (scanTurnCommanded &&
                        (now - scanStepSince) >= OPP_TURN_MS) {
                    scanTurnActive = 0;
                    scanTurnCommanded = 0;
                    scanStepSince = now;
                } else {
                    if (!scanTurnCommanded) {
                        scanTurnCommanded = 1;
                        scanStepSince = now;
                    }
                    Opponent_PivotScan();
                    lastWasTurning = 1;
                    return OPP_BUSY;
                }
            } else if ((now - scanStepSince) >= OPP_PAUSE_MS) {
                scanTurnActive = 1;
                scanTurnCommanded = 1;
                scanStepSince = now;
                Opponent_PivotScan();
                lastWasTurning = 1;
                return OPP_BUSY;
            }
            /* Motor_Stop() at function entry keeps the robot still during pause. */
            lastWasTurning = 0;
            return OPP_BUSY;
        }
        case APPROACH:
            /* Face the detected opponent and drive until the FRONT bumper hits. */
            if (elapsed >= OPP_APPROACH_MAX_MS) {
                /* Approach timeout without front bumper: not seen because approach did not overrun its time limit; stops unsafe prolonged forward driving. */
                Logger_Send("BRANCH OPP 6: approach timeout no FB\r\n");
                Motor_Stop();
                enabled = 0;
                phase = FAILED;
                return OPP_NOT_FOUND;
            }
            Motor_Forward(FAST_PWM);
            return OPP_BUSY;
        case AIM_CONFIRMED:
            Servo_StartShot(now);
            phase = FEEDING;
            return OPP_SHOT_STARTED;
        case FEEDING:
            if (Servo_UpdateShot(now)) {
                ++shots;
                phaseSince = now;
                if (shots >= SHOT_COUNT) {
                    enabled = 0;
                    rearTapeSamples = 0;
                    exitHeadingTravel = 0;
                    exitHeadingValid = 0;
                    phase = ENABLE_BACK_SENSORS ? EXIT_REVERSE : EXIT_TURN;
                } else {
                    phase = BETWEEN_SHOTS;
                }
            }
            return OPP_BUSY;
        case BETWEEN_SHOTS:
            if (elapsed >= BETWEEN_SHOTS_MS) {
                Servo_StartShot(now);
                phase = FEEDING;
            }
            return OPP_BUSY;
        case EXIT_REVERSE:
        {
            unsigned char tape[6] = {0};
            int detected = 0;
            if (TapeSensor_ReadDirection(1, tape) == SUCCESS)
                detected = tape[3] || tape[4] || tape[5];
            if (detected) {
                if (rearTapeSamples < EXIT_TAPE_SAMPLES) ++rearTapeSamples;
            } else {
                rearTapeSamples = 0;
            }
            if (rearTapeSamples >= EXIT_TAPE_SAMPLES) {
                Motor_Stop();
                phase = FINISHED;
                return OPP_FINISHED;
            }
            if (elapsed >= EXIT_REVERSE_MAX_MS) {
                Motor_Stop();
                phase = FAILED;
                return OPP_NOT_FOUND;
            }
            Motor_Reverse(NORMAL_PWM);
            return OPP_BUSY;
        }
        case EXIT_TURN:
            /* Simulated yaw is accurate; real robot uses a timed approximation. */
            if ((exitHeadingValid && exitHeadingTravel >= EXIT_TURN_DEG10) ||
                    (!exitHeadingValid && elapsed >= EXIT_TURN_REAL_MS) ||
                    elapsed >= EXIT_TURN_MAX_MS) {
                Motor_Stop();
                phase = FINISHED;
                return OPP_FINISHED;
            }
            Motor_TurnRight(SLOW_PWM);
            return OPP_BUSY;
        case FINISHED: return OPP_FINISHED;
        case FAILED: return OPP_NOT_FOUND;
        default: return OPP_NOT_FOUND;
    }
}

