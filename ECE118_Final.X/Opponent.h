#ifndef OPPONENT_H
#define OPPONENT_H
#include <stdint.h>

#define BEACON_INPUT PORTW03_BIT                   // Forward IR filter
#define BEACON_TRIS PORTW03_TRIS                   // Configure the beacon pin as an input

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

#endif
