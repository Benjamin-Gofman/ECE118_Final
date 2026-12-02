#ifndef OPPONENT_H
#define OPPONENT_H
#include <stdint.h>

/* Beacon analog input is V4 (RB3/AN3), owned by BeaconDetector.c */

#define OPP_RETRY_MS  3000                         // Retry scan if both towers are already finished
#define OPP_TURN_MS 40                             // Smaller scan step to avoid skipping distant opponents
#define OPP_PAUSE_MS 160                           // Check beam between smaller turns
#define OPP_FULL_TURN_MS 5000                      // PIC32 estimate for 360 degrees of active pivot
#define OPP_EARLY_LEFT_DEG10 450                   // First scan leg: 45 degrees left
#define OPP_EARLY_RIGHT_DEG10 900                  // Second scan leg: 90 degrees right
#define OPP_EARLY_LEFT_MS (OPP_FULL_TURN_MS / 8)   // PIC32 timed fallback for 45 degrees
#define OPP_EARLY_RIGHT_MS (OPP_FULL_TURN_MS / 4)  // PIC32 timed fallback for 90 degrees
#define OPP_SCAN_SAFETY_MS 40000                   // Upper limit for any scan
#define OPP_CONFIRM_SAMPLES 3                      // Consecutive target detections
#define OPP_APPROACH_MAX_MS 5000                   // Maximum forward approach without bumper contact
#define BETWEEN_SHOTS_MS 200                       // Pause between feed cycles
#define SHOT_COUNT 2                               // Required feed cycles
#define OPP_BYPASS_SIDE_MS 700
#define OPP_BYPASS_FORWARD_MS 700
#define OPP_BYPASS_TURN_DEG10 780
#define OPP_BYPASS_REVERSE_MS 400

#define EXIT_TURN_DEG10 900                        // 90 degrees measured in simulator (0.1 degree units)
#define EXIT_TURN_REAL_MS 1050                     // Calibrated estimate on PIC32: revise after testing
#define EXIT_TURN_MAX_MS 1800                      // Maximum turn duration
#define EXIT_REVERSE_MAX_MS 3000                   // Stop rather than reversing indefinitely
#define EXIT_TAPE_SAMPLES 3                        // Require stable tape detection while backing up

/* Opponent state machine; exit behavior follows ENABLE_BACK_SENSORS */
typedef enum {
    IDLE,
    SCAN,
    APPROACH,
    AIM_CONFIRMED,
    FEEDING,
    BETWEEN_SHOTS,
    EXIT_REVERSE,
    EXIT_TURN,
    FINISHED,
    FAILED
} Phase;

/* Result returned by each nonblocking opponent update */
typedef enum {
    OPP_BUSY = 0,
    OPP_TARGET_FOUND,
    OPP_SHOT_STARTED,
    OPP_FINISHED,
    OPP_NOT_FOUND
} OpponentResult;

// Advance opponent search, approach, feeding, or exit without blocking
OpponentResult Opponent_Update(uint32_t now);

// Reset opponent state and configure the IR filter input
void Opponent_Init(void);

// Disable filter target detection
void Opponent_Disable(void);

// Start scanning for an opponent after a bumper event
void Opponent_Start(uint32_t now);

// After both tower shots, search for the opponent and approach once found
void Opponent_StartAfterTowers(uint32_t now);

// Begin the feeder sequence after confirmed bumper contact
void Opponent_StartFeeding(uint32_t now);

// Use the latest yaw reading to limit scan and exit turns
void Opponent_SetHeadingTenths(int heading);

// Stop the opponent routine and close both gates
void Opponent_Cancel(void);

// Return the number of completed shots at the opponent
unsigned char Opponent_ShotsCompleted(void);

/* Numbered opponent obstacle bypass, independent of target scanning */
void Opponent_StartBypass(uint32_t now);
void Opponent_StartBypassRetry(uint32_t now);
OpponentResult Opponent_BypassUpdate(uint32_t now);
int Opponent_BypassStageNumber(void);
void Opponent_BypassCancel(void);

/* Opponent evidence is distinct from the analog beacon's PRESENT state.
 * Side two allows one shot during repeat STEP 7, with TOP optional. */
typedef enum {
    OPPONENT_NONE = 0,
    OPPONENT_SIDE_ONE = 1,
    OPPONENT_SIDE_TWO = 2,
    OPPONENT_BOTH = 3
} OpponentStatus;
OpponentStatus Opponent_GetStatus(void);
const char *Opponent_StatusName(void);

/* Record beacon evidence from one physical bumper contact */
void Opponent_ContactBegin(int secondSide);
void Opponent_ContactSample(void);
void Opponent_ContactEnd(void);
void Opponent_ResetSides(void);
int Opponent_SidesConfirmed(void);
int Opponent_ShotClaim(void);
#endif
