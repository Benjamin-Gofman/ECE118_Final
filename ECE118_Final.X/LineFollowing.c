#include "LineFollowing.h"
#include "Motor.h"

#define TAPE_REACQUIRE_SAMPLES 40 // Limit tape realignment to 400 ms at 10 ms per update.
#define TAPE_LOSS_HOLD_SAMPLES  25 // Keep FOLLOW_TAPE through brief 250 ms tape-edge dropouts.
#define TAPE_STEER_CONFIRM_SAMPLES 3 // Confirm a steering change for 30 ms before applying it.

static unsigned char tapeFound = 0;
static unsigned char tapeLostSamples = 0;
static unsigned char steerMode = 0; // 0 = straight, 1 = gentle correction toward the tape.
static unsigned char steerCandidate = 0; // Pending steering mode from recent sensors.
static unsigned char steerCandidateSamples = 0; // Consecutive samples supporting the change.
static unsigned char lastTravelReverse = 0; // Detect direction changes and reset steering history.

// Set motor direction while preserving the physical left/right wheel mapping.
static void SetMotorSpeeds(unsigned char reverse,
        unsigned int leftPwm, unsigned int rightPwm) {
    Motor_Direction(reverse ? REVERSE : FORWARD);
    Motor_SetLeftSpeed(leftPwm);
    Motor_SetRightSpeed(rightPwm);
}

// Mirror all steering commands when the rear sensors lead in reverse travel.
static void SetTapeSteering(unsigned char reverse,
        unsigned int leftPwm, unsigned int rightPwm) {
    SetMotorSpeeds(reverse,
            reverse ? rightPwm : leftPwm,
            reverse ? leftPwm : rightPwm);
}

// Reset tape history and the short realignment attempt after navigation recovery.
void Set_TapeFound(unsigned char found) {
    tapeFound = found;
    tapeLostSamples = 0;
    steerMode = 0;
    steerCandidate = 0;
    steerCandidateSamples = 0;
}

// Apply identical tracking, initial search, and tape-loss recovery in both directions.
static unsigned char FollowTape(unsigned char reverse,
        unsigned char leftOnTape, unsigned char middleOnTape) {
    if (leftOnTape || middleOnTape) {
        unsigned char requestedSteer = leftOnTape && !middleOnTape;
        tapeFound = 1;
        tapeLostSamples = 0;

        // Ignore one- or two-sample tape edge flicker before changing wheel speeds.
        if (requestedSteer != steerCandidate) {
            steerCandidate = requestedSteer;
            steerCandidateSamples = 1;
        } else if (steerCandidateSamples < TAPE_STEER_CONFIRM_SAMPLES) {
            steerCandidateSamples++;
        }
        if (steerCandidateSamples >= TAPE_STEER_CONFIRM_SAMPLES) {
            steerMode = steerCandidate;
        }

        if (middleOnTape) {
            // Mirror the wheel speeds in reverse to steer the chassis
            // left in both travel directions when the middle sensor sees tape.
            SetTapeSteering(reverse, SNAIL_PWM, SLOW_PWM);
        } else if (steerMode) {
            // Gently steer toward the leading left sensor with mirrored wheel speeds.
            SetTapeSteering(reverse, SLOW_PWM, SNAIL_PWM);
        } else {
            // Keep both wheels equal while the middle sensor tracks the tape.
            SetTapeSteering(reverse, SLOW_PWM, SLOW_PWM);
        }
        return 1;
    }

    if (!tapeFound) {
        // Search straight until the tape is first found in either direction.
        SetTapeSteering(reverse, DRIVE_PWM, DRIVE_PWM);
        return 0;
    }

    if (tapeLostSamples < TAPE_REACQUIRE_SAMPLES) {
        tapeLostSamples++;
        // Briefly correct position using the same mirrored steering rule.
        SetTapeSteering(reverse, SNAIL_PWM, SLOW_PWM);
    } else {
        // Prevent continuous circling if tape remains lost after 400 ms.
        SetTapeSteering(reverse, SLOW_PWM, SLOW_PWM);
    }
    // Short sensor dropouts should not oscillate the navigation state every 10 ms.
    return tapeLostSamples < TAPE_LOSS_HOLD_SAMPLES;
}

// Select the leading sensors, then use the same tracking logic in both directions.
unsigned char LineFollowing(const unsigned char onTape[6],
        unsigned char reverse) {
    // Forward = FL, Backward = RL
    unsigned char leftOnTape = onTape[reverse ? 3 : 0];
    // Forward = FM, Backward = RM
    unsigned char middleOnTape = onTape[reverse ? 4 : 1];
    // Forward = FR, Backward = RR
    unsigned char rightOnTape = onTape[reverse ? 5 : 2];

    if (reverse != lastTravelReverse) {
        // A bumper direction reversal must start with fresh, mirrored steering history.
        lastTravelReverse = reverse;
        steerMode = 0;
        steerCandidate = 0;
        steerCandidateSamples = 0;
    }

    if (rightOnTape) {
        // Leave critical FR/RR boundary recovery to Navigation.c.
        Motor_Stop();
        return 1;
    }

    return FollowTape(reverse, leftOnTape, middleOnTape);
}

