#ifdef __XC32

#include <xc.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Logger.h"
#include "LoggerFlash.h"
#include "Motor.h"
#include "TapeSensor.h"

// UART message queue
static int head, tail; // Positions for reading and writing UART messages
static int commandLen; // Number of characters in the current command
static int runEnabled; // Indicates whether the Kill Switch is ON
static int onCandidate, offCandidate; // Tracks possible Kill Switch changes
static int lastState = -1; // Last logged robot state
static int lastDir = -1; // Last logged robot direction
static int stateTimingValid; // Indicates whether STATE timing has started
static uint32_t lastLog; // Time of the last UART log
static uint32_t onCandidateSince, offCandidateSince; // Time when each switch change was first detected
static uint32_t lastStateChangeMs; // Time of the last STATE change
static char command[CMD_SIZE]; // Buffer for incoming UART commands
static char queue[LOG_BUFFER]; // Buffer for outgoing UART messages

/* Queue a UART reply even when the kill switch is OFF */
void Logger_RawReply(const char *message) {
    int i, n, used;

    if (!message) return;

    n = strlen(message);
    used = (head + LOG_BUFFER - tail) % LOG_BUFFER;

    // Drop the message if there is not enough space
    if (n > LOG_BUFFER - used - 1) return;

    for (i = 0; i < n; ++i) {
        queue[head] = message[i];
        head = (head + 1) % LOG_BUFFER;
    }
}

/* Print the firmware compilation date and time over UART */
static void Logger_PrintBuild(void) {
    Logger_RawReply(FW_BUILD_BANNER);
}

/* Check whether the Kill Switch is ON */
static int OnIndication(void) {
    return (PORTB & (1 << 13)) && (PORTB & (1 << 3));
}

/* Check whether the Kill Switch is OFF */
static int OffIndication(void) {
    return !(PORTB & (1 << 13)) && !(PORTB & (1 << 3));
}

/* Send a message over UART and optionally save it to Flash */
static void Logger_SendRecord(const char *msg, int saveFlash) {
    if (!msg || !runEnabled) return;

    if (saveFlash && !LoggerFlash_QueueMessage(msg)) {
        // Report when a message cannot be saved
        Logger_RawReply("[LOG] FLASH EVENT NOT QUEUED\r\n");
    }

    Logger_RawReply(msg);
}

/* Send a message to both UART and Flash */
void Logger_Send(const char *msg) {
    Logger_SendRecord(msg, 1);
}

/* Read commands received from the computer over UART */
static void Logger_PollCommand(void) {
    int count = 32;

    if (!U1MODEbits.ON || !U1STAbits.URXEN) return;

    // Clear UART receive errors
    if (U1STAbits.OERR) U1STAbits.OERR = 0;

    while (count-- && U1STAbits.URXDA) {
        char c = (char) U1RXREG;

        // Process a command when Enter is pressed
        if (c == '\r' || c == '\n') {
            command[commandLen] = 0;

            if (!strcmp(command, "LOG DUMP"))
                LoggerFlash_RequestDump();

            else if (!strcmp(command, "LOG STATUS"))
                LoggerFlash_Status();

            else if (!strcmp(command, "LOG CLEAR"))
                Logger_RawReply(
                    "[LOG] CLEAR ON NEXT SWITCH ON ONLY\r\n");

            commandLen = 0;

        } else if (c >= 32 && c <= 126) {
            // Store printable characters
            if (commandLen < CMD_SIZE - 1)
                command[commandLen++] = c;
            else
                commandLen = 0;
        }
    }
}

/* Initialize UART logging, timers, and Flash Logger */
void Logger_Init(void) {
    // Keep both motor-enable inputs digital after ADC initialization
    AD1PCFGSET = (1u << 13) | (1u << 3);
    TRISBSET = (1u << 13) | (1u << 3);
    head = tail = commandLen = 0;

    lastState = lastDir = -1;
    lastLog = 0;

    lastStateChangeMs = 0;
    stateTimingValid = 0;

    runEnabled = onCandidate = offCandidate = 0;
    onCandidateSince = offCandidateSince = 0;

    // Enable UART1 receive pin
    TRISFSET = (1 << 2);
    U1STASET = (1 << 12);

    if (U1STAbits.OERR) U1STAbits.OERR = 0;

    // Initialize Flash storage and check for previous logs
    LoggerFlash_Init();
    LoggerFlash_ArmInitialDump();

    Logger_PrintBuild();
}

/* Update Flash logging and send pending UART data */
void Logger_Service(uint32_t now) {
    LoggerFlash_Service(now, runEnabled);
    Logger_Flush();
}

/* Check the Kill Switch with a short delay to avoid false changes */
unsigned char Logger_RunEnabled(uint32_t now) {
    if (runEnabled) {

        // Robot is running, check whether the switch turned OFF
        if (OffIndication()) {
            if (!offCandidate) {
                offCandidate = 1;
                offCandidateSince = now;

            } else if (now - offCandidateSince >= OFF_CONFIRM_MS) {

                // Stop live logging and prepare Flash dump
                runEnabled = 0;
                LoggerFlash_SwitchOff(now);

                onCandidate = offCandidate = 0;

                // Discard pending live UART messages
                head = tail = 0;
            }

        } else {
            offCandidate = 0;
        }

    } else if (OnIndication()) {

        // Robot is stopped, check whether the switch turned ON
        if (!onCandidate) {
            onCandidate = 1;
            onCandidateSince = now;

        } else if (now - onCandidateSince >= KILL_ON_CONFIRM_MS) {

            // Clear the previous Flash journal for the new run
            int resetOK = LoggerFlash_BeginNewRun();

            LoggerFlash_SwitchOn();
            runEnabled = 1;

            onCandidate = offCandidate = 0;
            head = tail = 0;

            // Reset state tracking for the new run
            lastState = lastDir = -1;
            lastLog = now;

            lastStateChangeMs = 0;
            stateTimingValid = 0;

            Logger_PrintBuild();

            if (!resetOK)
                Logger_RawReply(
                    "[LOG] FLASH NEW RUN RESET FAILED; RECORDING OFF\r\n");

            Logger_Send(
                    "ROBOT: time, state, dir, tape(FL,FM,FR|RL,RM,RR), FB, TOP, PWM_L, PWM_R\r\n");
        }

    } else {
        onCandidate = 0;
    }

    return runEnabled;
}

/* Return whether the robot motors are allowed to run */
unsigned char Logger_MotorsEnabled(void) {
    return runEnabled;
}

/* Convert a robot state into a readable name */
static const char *Logger_StateName(RobotState state) {
    static const char *const names[] = {
        "FIND_TAPE",
        "FOLLOW_TAPE",
        "BOUNDARY_BACK_UP",
        "BOUNDARY_TURN",
        "OPP_SEARCH",
        "OPP_APPROACH",
        "OPP_SHOT",
        "TOWER_SHOT",
        "DONE",
        "OPP_BACK_UP",
        "OPP_BYPASS_1",
        "OPP_BYPASS_2",
        "OPP_BYPASS_3"
    };

    int index = state;

    if (index < 0 || index >= sizeof (names) / sizeof (names[0]))
        return "UNKNOWN";

    return names[index];
}

/* Send queued UART messages and saved Flash dump data */
void Logger_Flush(void) {
    int left = LOG_BUDGET;

    // Check incoming commands and write pending Flash messages
    Logger_PollCommand();
    LoggerFlash_WriteService();

    if (!U1MODEbits.ON || !U1STAbits.UTXEN) return;

    // Send live UART messages first
    while (left && head != tail && !U1STAbits.UTXBF) {
        U1TXREG = queue[tail];
        tail = (tail + 1) % LOG_BUFFER;
        left--;
    }

    // Send saved Flash data when a dump is active
    while (left && LoggerFlash_DumpActive() && !U1STAbits.UTXBF) {
        int c = LoggerFlash_DumpNext();

        if (c < 0) {
            if (c == -1)
                Logger_RawReply("[LOG] FLASH DUMP END\r\n");
            break;
        }

        if (c == 0xFF) continue;

        U1TXREG = (unsigned char) c;
        left--;
    }
}

/* Log the current robot state and sensor values
 * UART shows periodic updates, while Flash saves STATE/DIR changes */
void Logger_Update(uint32_t now, RobotState state, unsigned char reverse,
        unsigned char fb, const unsigned char tape[6]) {
    char uartLine[160];
    char flashLine[192];
    char dtField[24];

    uint32_t dtMs;
    int uartLen, flashLen, changed, dirChanged;

    if (!runEnabled) return;

    // Detect changes in robot state or direction
    changed = (state != lastState);
    dirChanged = (reverse != lastDir);

    // Log changes immediately, or print a periodic UART update
    if (changed || dirChanged || now - lastLog >= LOG_PERIOD) {

        // Live UART uses the original format without dt
        uartLen = snprintf(uartLine, sizeof (uartLine),
                "t=%lu STATE=%s DIR=%c TAPE=%u%u%u|%u%u%u FB=%u TOP=%u PWM=%+d/%+d\r\n",
                (unsigned long) now,
                Logger_StateName(state),
                reverse ? 'R' : 'F',
                tape[0], tape[1], tape[2],
                tape[3], tape[4], tape[5],
                fb,
                TapeSensor_CheckBanner(),
                Motor_GetSignedLeftPWM(),
                Motor_GetSignedRightPWM());

        // Calculate time since the previous STATE change, only used for Flash logging
        dtMs = stateTimingValid ? now - lastStateChangeMs : 0;

        if (changed) {
            lastStateChangeMs = now;
            stateTimingValid = 1;
        }

        // Save only STATE or DIR changes to Flash
        if ((changed || dirChanged) &&
                uartLen > 0 && uartLen < sizeof (uartLine)) {

            // Create the aligned dt field
            snprintf(dtField, sizeof (dtField),
                    "dt=%lums", (unsigned long) dtMs);

            flashLen = snprintf(flashLine, sizeof (flashLine),
                    "t=%lu %-9s STATE=%s DIR=%c TAPE=%u%u%u|%u%u%u FB=%u TOP=%u PWM=%+d/%+d\r\n",
                    (unsigned long) now,
                    dtField,
                    Logger_StateName(state),
                    reverse ? 'R' : 'F',
                    tape[0], tape[1], tape[2],
                    tape[3], tape[4], tape[5],
                    fb,
                    TapeSensor_CheckBanner(),
                    Motor_GetSignedLeftPWM(),
                    Motor_GetSignedRightPWM());

            // Add the event to the Flash write queue
            if (flashLen > 0 &&
                    flashLen < sizeof (flashLine) &&
                    !LoggerFlash_QueueMessage(flashLine)) {

                Logger_RawReply(
                        "[LOG] FLASH EVENT NOT QUEUED\r\n");
            }
        }

        // Send the regular message to live UART
        if (uartLen > 0 && uartLen < sizeof (uartLine))
            Logger_RawReply(uartLine);

        // Remember the last logged state and time
        lastState = state;
        lastDir = reverse;
        lastLog = now;
    }

    Logger_Flush();
}

#endif
