#ifndef LOGGER_FLASH_H
#define LOGGER_FLASH_H

#include <stdint.h>

// Stores robot logs in the internal 4KB Flash page
// Handles saving, clearing, and reading saved logs

#define FLASH_LOG_KVA 0xBD01E000           // Flash address for reading logs
#define FLASH_LOG_PA  0x1D01E000           // Physical address for writing and erasing
#define FLASH_PAGE_BYTES 4096              // Flash page size (4 KB)
#define FLASH_GUARD_OFFSET 4092            // Offset of the marker in the last 4 bytes
#define FLASH_LOG_BYTES FLASH_GUARD_OFFSET // Space available for logs
#define FLASH_GUARD_VALUE 0x524F4231       // Marker identifying the Flash page
#define FLASH_LOG_MAGIC 0x31474F4C         // Magic number identifying log data
#define FLASH_QUEUE_BYTES 2048             // RAM buffer for pending Flash logs
#define FLASH_STATUS_MS 5000               // Flash status interval (5 seconds)
#define FLASH_OFF_DUMP_DELAY_MS 5000       // Delay before dumping logs after switch OFF

// Initialize Flash logging and check for saved data
void LoggerFlash_Init(void);

/* Clear old logs and start recording a new run
 * Returns whether the new run was started successfully */
int LoggerFlash_BeginNewRun(void);

// Schedule a dump of previously saved logs
void LoggerFlash_ArmInitialDump(void);

// Handle Kill Switch OFF and schedule a log dump
void LoggerFlash_SwitchOff(uint32_t now);

// Handle Kill Switch ON
void LoggerFlash_SwitchOn(void);

// Update Flash logging and automatic dump timing
void LoggerFlash_Service(uint32_t now, int enabled);

// Add a message to the Flash write queue
int LoggerFlash_QueueMessage(const char *message);

// Write pending messages from the queue to Flash
void LoggerFlash_WriteService(void);

// Start sending saved Flash logs over UART
void LoggerFlash_RequestDump(void);

// Send the current Flash status over UART
void LoggerFlash_Status(void);

// Check whether a Flash dump is in progress
int LoggerFlash_DumpActive(void);

/* Send the next character of the Flash dump
 * Returns whether a character was sent */
int LoggerFlash_DumpNext(void);

#endif
