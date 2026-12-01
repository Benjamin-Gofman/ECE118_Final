#ifdef __XC32
/* Internal PIC32 program Flash journal. Deliberately separate from UART Logger.c.
 * Guarded test page: 0xBD01E000. Page ownership by ds30 remains unverified.
 * Only a confirmed inferred OFF->ON run begins an erase. Hardware recovery
 * capability is recommended. Never touch 0xBD01F000.
 */
#include <xc.h>
#include <stdint.h>
#include <string.h>
#include "LoggerFlash.h"
#include "Logger.h"

static int flashHead, flashTail; // Positions for adding and removing logs from the queue
static int flashOffset; // Current write position in Flash
static int flashReady, flashFault, flashFull; // Flash status: ready, error, or full
static int offDumpArmed, offDumpSent; // Tracks automatic dump after Kill Switch OFF
static int flashDiagnosticClockStarted; // Indicates whether the diagnostic timer has started

// Flash error codes: 1 = invalid marker, 2 = unexpected data,
// 3 = erase failed, 4 = magic write failed, 5 = log write failed
static int flashFaultReason, flashFaultOffset; // Error type and location in Flash

static int flashDumpOffset = -1; // Current read position (-1 means no active dump)
static int flashDumpEnd; // End position of saved log data
static uint32_t flashFaultObserved, flashFaultNvmcon; // Flash data and NVM register value at error
static uint32_t offSince; // Time when Kill Switch turned OFF
static uint32_t nextFlashStatus; // Time for the next Flash status message
static unsigned char flashQueue[FLASH_QUEUE_BYTES]; // RAM buffer for logs waiting to be saved

/* Read one 32-bit word from the Flash journal */
static uint32_t Flash_ReadWord(int offset) {
    return *(const volatile uint32_t *)(uintptr_t) (FLASH_LOG_KVA + offset);
}

/* Program a journal word only after the ROB1 guard check */
static int Flash_ProgramWord(int offset, uint32_t value) {
    unsigned int flags;
    uint32_t status;
    if (offset < 0 || offset >= FLASH_LOG_BYTES || (offset & 3)) return 0;
    if (Flash_ReadWord(FLASH_GUARD_OFFSET) != FLASH_GUARD_VALUE) return 0;
    if (Flash_ReadWord(offset) != 0xFFFFFFFF) return 0;
    NVMADDR = FLASH_LOG_PA + offset;
    NVMDATA = value;
    flags = __builtin_disable_interrupts();
    NVMCON = 0x4001;
    NVMKEY = 0xAA996655;
    NVMKEY = 0x556699AA;
    NVMCONSET = 0x8000;
    while (NVMCON & 0x8000) {
    }
    status = NVMCON;
    NVMCONCLR = 0x4000;
    if (flags & 1) __builtin_enable_interrupts();
    return !(status & 0x3000) && Flash_ReadWord(offset) == value;
}

/* One destructive page erase per confirmed new run, never during DUMP.
 * No writes if the previously verified ROB1 guard is missing.
 * This marker is a safety interlock, not proof of ds30 page ownership.
 */
int LoggerFlash_BeginNewRun(void) {
    int offset;
    uint32_t status;
    unsigned int flags;
    if (!flashReady || flashFault ||
            Flash_ReadWord(FLASH_GUARD_OFFSET) != FLASH_GUARD_VALUE) {
        flashFault = 1;
        flashReady = 0;
        return 0;
    }
    // Stop stale dump and drop queued bytes from the previous run 
    flashDumpOffset = -1;
    flashHead = flashTail = 0;
    // Exact page address
    NVMADDR = FLASH_LOG_PA;
    flags = __builtin_disable_interrupts();
    NVMCON = 0x4004; // PIC32MX Page Erase operation
    NVMKEY = 0xAA996655;
    NVMKEY = 0x556699AA;
    NVMCONSET = 0x8000;
    while (NVMCON & 0x8000) {
    }
    status = NVMCON;
    NVMCONCLR = 0x4000;
    if (flags & 1) __builtin_enable_interrupts();
    if (status & 0x3000) goto fail;
    for (offset = 0; offset < FLASH_PAGE_BYTES; offset += 4) {
        if (Flash_ReadWord(offset) != 0xFFFFFFFF) goto fail;
    }
    /* A fresh guard cannot be programmed with Flash_ProgramWord(): that
     * function deliberately refuses writes when the guard is absent.
     * The guard address is hardcoded and is the ONLY permitted exception.
     */
    NVMADDR = FLASH_LOG_PA + FLASH_GUARD_OFFSET;
    NVMDATA = FLASH_GUARD_VALUE;
    flags = __builtin_disable_interrupts();
    NVMCON = 0x4001;
    NVMKEY = 0xAA996655;
    NVMKEY = 0x556699AA;
    NVMCONSET = 0x8000;
    while (NVMCON & 0x8000) {
    }
    status = NVMCON;
    NVMCONCLR = 0x4000;
    if (flags & 1) __builtin_enable_interrupts();
    if ((status & 0x3000) ||
            Flash_ReadWord(FLASH_GUARD_OFFSET) != FLASH_GUARD_VALUE)
        goto fail;
    // Erased region + marker exactly matches Flash_Init's blank layout
    flashOffset = 4;
    flashFull = 0;
    flashReady = 1;
    flashFault = 0;
    flashFaultReason = 0;
    flashFaultOffset = 0;
    flashFaultObserved = 0;
    flashFaultNvmcon = 0;
    return 1;
fail:
    flashReady = 0;
    flashFault = 1;
    flashFaultReason = 3;
    flashFaultNvmcon = NVMCON;
    return 0;
}

/* Initialize the Flash journal and check saved data */
void LoggerFlash_Init(void) {
    int offset;
    uint32_t marker = Flash_ReadWord(0);
    flashHead = flashTail = flashOffset = 0;
    flashFault = flashFull = 0;
    flashFaultReason = flashFaultOffset = 0;
    flashFaultObserved = flashFaultNvmcon = 0;
    flashDumpOffset = -1;
    flashDiagnosticClockStarted = 0;
    nextFlashStatus = 0;
    offSince = 0;
    offDumpArmed = 0;
    offDumpSent = 0;
    /* The ROB1 marker is the positive consent/identity check for this page.
     * Never touch an unmarked or unexpectedly altered page.
     */
    flashReady = Flash_ReadWord(FLASH_GUARD_OFFSET) == FLASH_GUARD_VALUE &&
            (marker == 0xFFFFFFFF || marker == FLASH_LOG_MAGIC);
    if (!flashReady) {
        flashFault = 1;
        flashFaultReason = 1;
        flashFaultObserved = marker;
        return;
    }
    // An erased marker with non-erased contents may belong to something else */
    if (marker == 0xFFFFFFFF) {
        for (offset = 4; offset < FLASH_LOG_BYTES; offset += 4) {
            if (Flash_ReadWord(offset) != 0xFFFFFFFF) {
                flashReady = 0;
                flashFault = 1;
                flashFaultReason = 2;
                flashFaultOffset = offset;
                flashFaultObserved = Flash_ReadWord(offset);
                return;
            }
        }
    }
    flashOffset = 4;
    if (marker == FLASH_LOG_MAGIC) {
        for (offset = 4; offset < FLASH_LOG_BYTES; offset += 4) {
            if (Flash_ReadWord(offset) == 0xFFFFFFFF) break;
        }
        flashOffset = offset;
        /* A hole or malformed suffix can be an interrupted write or foreign
         * data. Stop instead of attempting to fill it. */
        for (; offset < FLASH_LOG_BYTES; offset += 4) {
            if (Flash_ReadWord(offset) != 0xFFFFFFFF) {
                flashReady = 0;
                flashFault = 1;
                flashFaultReason = 2;
                flashFaultOffset = offset;
                flashFaultObserved = Flash_ReadWord(offset);
                return;
            }
        }
    }
    flashFull = flashOffset >= FLASH_LOG_BYTES;
}

/* Called on the navigation timer, even when motor power is OFF.
 * No periodic dump retries. Re-arm only after an observed ON->OFF transition.
 */
void LoggerFlash_Service(uint32_t now, int enabled) {
    if (!flashDiagnosticClockStarted) {
        flashDiagnosticClockStarted = 1;
        nextFlashStatus = now + FLASH_STATUS_MS;
        return;
    }
    if (nextFlashStatus && (int32_t) (now - nextFlashStatus) >= 0) {
        nextFlashStatus = 0;
        if (flashFault || !flashReady)
            Logger_RawReply("[LOG] FLASH UNAVAILABLE (PAGE CHECK FAILED)\r\n");
        else if (flashFull)
            Logger_RawReply("[LOG] FLASH FULL (WRITE STOPPED)\r\n");
        else if (flashOffset <= 4)
            Logger_RawReply("[LOG] FLASH EMPTY\r\n");
        else
            Logger_RawReply("[LOG] FLASH READY\r\n");
    }
    // One dump per OFF session; there is no reliable PuTTY-open event
    if (enabled || !offDumpArmed || offDumpSent ||
            (now - offSince) < FLASH_OFF_DUMP_DELAY_MS)
        return;
    if (flashDumpOffset >= 0) return;
    // Do not repeat automatically if the page is currently empty or invalid
    offDumpSent = 1;
    if (!flashReady || flashFault || flashOffset <= 4) return;
    flashDumpOffset = 4;
    flashDumpEnd = flashOffset;
    Logger_RawReply("\r\n\r\n[LOG] FLASH AUTO DUMP BEGIN\r\n");
}

/* Add a message to the Flash write queue */
int LoggerFlash_QueueMessage(const char *message) {
    int i, size, freeBytes, n = strlen(message);
    // One line per message, padded with erased (0xff) bytes to a word
    int padded = (n + 3) & ~3;
    if (!flashReady || flashFault || flashFull) return 0;
    size = (flashHead + FLASH_QUEUE_BYTES - flashTail) % FLASH_QUEUE_BYTES;
    freeBytes = FLASH_QUEUE_BYTES - size - 1;
    if (padded > freeBytes || padded > FLASH_QUEUE_BYTES - 1) return 0;
    for (i = 0; i < padded; ++i) {
        flashQueue[flashHead] = i < n ? (unsigned char) message[i] : 0xff;
        flashHead = (flashHead + 1) % FLASH_QUEUE_BYTES;
    }
    return 1;
}

/* Write queued log messages to Flash */
void LoggerFlash_WriteService(void) {
    unsigned char bytes[4];
    uint32_t word;
    int i;
    if (!flashReady || flashFault) return;
    if (Flash_ReadWord(FLASH_GUARD_OFFSET) != FLASH_GUARD_VALUE) {
        flashFault = 1;
        return;
    }
    if (Flash_ReadWord(0) == 0xFFFFFFFF) {
        if (!Flash_ProgramWord(0, FLASH_LOG_MAGIC)) {
            flashFault = 1;
            flashFaultReason = 4;
            flashFaultObserved = Flash_ReadWord(0);
            flashFaultNvmcon = NVMCON;
        }
        return;
    }
    if (flashHead == flashTail || flashFull) return;
    if (flashOffset >= FLASH_LOG_BYTES) {
        flashFull = 1;
        return;
    }
    for (i = 0; i < 4; ++i) {
        bytes[i] = flashQueue[flashTail];
        flashTail = (flashTail + 1) % FLASH_QUEUE_BYTES;
    }
    word = bytes[0] |
            (bytes[1] << 8) |
            (bytes[2] << 16) |
            ((uint32_t) bytes[3] << 24);
    if (!Flash_ProgramWord(flashOffset, word)) {
        flashFault = 1;
        flashFaultReason = 5;
        flashFaultOffset = flashOffset;
        flashFaultObserved = Flash_ReadWord(flashOffset);
        flashFaultNvmcon = NVMCON;
        return;
    }
    flashOffset += 4;
    if (flashOffset >= FLASH_LOG_BYTES) flashFull = 1;
}

/* Called when a confirmed switch OFF transition occurs */
void LoggerFlash_SwitchOff(uint32_t now) {
    offDumpArmed = 1;
    offDumpSent = 0;
    offSince = now;
}

/* Cancel the pending automatic dump when the switch turns ON */
void LoggerFlash_SwitchOn(void) {
    offDumpArmed = 0;
    offDumpSent = 0;
}

/* Schedule a dump of saved logs after initialization */
void LoggerFlash_ArmInitialDump(void) {
    offDumpArmed = 1;
    offDumpSent = 0;
    offSince = 0;
}

/* Start reading saved logs over UART */
void LoggerFlash_RequestDump(void) {
    if (flashReady && !flashFault && flashOffset > 4) {
        flashDumpOffset = 4;
        flashDumpEnd = flashOffset;
        Logger_RawReply("[LOG] FLASH DUMP BEGIN\r\n");
    } else {
        Logger_RawReply("[LOG] FLASH UNAVAILABLE OR EMPTY\r\n");
    }
}

/* Print Flash journal status over UART */
void LoggerFlash_Status(void) {
    if (flashFault || !flashReady)
        Logger_RawReply("[LOG] FLASH UNAVAILABLE (PAGE CHECK FAILED)\r\n");
    else if (flashFull)
        Logger_RawReply("[LOG] FLASH FULL (WRITE STOPPED)\r\n");
    else if (flashOffset <= 4)
        Logger_RawReply("[LOG] FLASH EMPTY\r\n");
    else
        Logger_RawReply("[LOG] FLASH READY\r\n");
}

/* Check whether a Flash dump is currently active */
int LoggerFlash_DumpActive(void) {
    return flashDumpOffset >= 0;
}

/* -2: no dump, -1: dump completed, 0..255: next byte.
 * Padding bytes (0xFF) are ignored by the UART caller. */
int LoggerFlash_DumpNext(void) {
    if (flashDumpOffset < 0) return -2;
    if (flashDumpOffset >= flashDumpEnd) {
        flashDumpOffset = -1;
        return -1;
    }
    return *(const volatile unsigned char *) (FLASH_LOG_KVA + flashDumpOffset++);
}

#endif /* __XC32 */
