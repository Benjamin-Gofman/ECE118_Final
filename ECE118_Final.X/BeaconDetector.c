#include <string.h>
#include <stdio.h>
#include <BOARD.h>
#include <AD.h>
#include "BeaconDetector.h"
#include "Logger.h"
#include "ES_Configure.h"

#if BEACON_BENCH_TEST
#define Beacon_Log Logger_RawReply
#else
#define Beacon_Log Logger_Send
#endif

#if !BEACON_BENCH_TEST && !defined(ECE118_SIM_DRIVE)
#error "V4 bench build requires BEACON_BENCH_TEST because RB3 is used by the motor-enable check"
#endif
#define BEACON_ADC_PIN AD_PORTV4
#define BEACON_MAX_SAMPLE_GAP_MS (3u * BEACON_SAMPLE_MS)

static BeaconDetector detector;
static uint32_t startedAt, lastValidAt, lastReportAt;
static uint8_t valid, fault, adcRequested, monitoring;

/* Report V4 samples during either contact confirmation or 360-degree search */
static void Beacon_Report(const char *label) {
    char msg[164];
    if (valid) {
        snprintf(msg, sizeof(msg),
                "BEACON %s: V4 raw=%u now=%umV filtered=%umV %s valid=1\r\n",
                label, (unsigned)detector.raw,
                (unsigned)BeaconDetector_Millivolts(detector.raw),
                (unsigned)detector.filteredMv,
                detector.present ? "PRESENT" : "ABSENT");
    } else {
        snprintf(msg, sizeof(msg), "BEACON %s: V4 %s valid=0\r\n",
                label, fault ? "FAULT" : "WAIT_ADC");
    }
    Beacon_Log(msg);
}


/* Preserve the tested Q8 filter, 1910/1895 mV hysteresis and 100-ms confirmation */
void BeaconDetector_Reset(BeaconDetector *d) { memset(d, 0, sizeof(*d)); }
uint16_t BeaconDetector_Millivolts(uint16_t raw) {
    return (uint16_t)(((uint32_t)raw * BEACON_ADC_REFERENCE_MV + BEACON_ADC_MAX / 2u) / BEACON_ADC_MAX);
}
BeaconChange BeaconDetector_Update(BeaconDetector *d, uint16_t raw, uint32_t now) {
    uint8_t qualifies;
    if (raw > BEACON_ADC_MAX) {
        const uint8_t wasPresent = d->present;
        BeaconDetector_Reset(d);
        return wasPresent ? BeaconLost : BeaconUnchanged;
    }
    if (!d->initialized || (uint32_t)(now - d->lastSampleMs) > BEACON_MAX_SAMPLE_GAP_MS) {
        d->filteredQ8 = (uint32_t)raw * 256u;
        d->qualifying = 0;
    } else {
        const int32_t error = (int32_t)raw * 256 - (int32_t)d->filteredQ8;
        d->filteredQ8 = (uint32_t)((int32_t)d->filteredQ8 + error / 4);
    }
    d->initialized = 1;
    d->lastSampleMs = now;
    d->raw = raw;
    d->filteredMv = BeaconDetector_Millivolts((uint16_t)((d->filteredQ8 + 128u) / 256u));
    qualifies = d->present ? (d->filteredMv <= BEACON_OFF_MV) :
                             (d->filteredMv >= BEACON_ON_MV);
    if (!qualifies) { d->qualifying = 0; return BeaconUnchanged; }
    if (!d->qualifying) { d->qualifying = 1; d->candidateSinceMs = now; }
    if ((uint32_t)(now - d->candidateSinceMs) < BEACON_CONFIRM_MS) return BeaconUnchanged;
    d->present = !d->present;
    d->qualifying = 0;
    return d->present ? BeaconFound : BeaconLost;
}

/* BOARD_Init is built with DISABLE_ADINIT in this project; main calls AD_Init once */
int Beacon_Init(uint32_t now) {
    BeaconDetector_Reset(&detector);
    valid = fault = adcRequested = monitoring = 0;
    startedAt = lastValidAt = lastReportAt = now;
    if (AD_AddPins(BEACON_ADC_PIN) != SUCCESS) {
        fault = 1;
        Beacon_Log("BEACON FAULT: V4 AD_AddPins failed\r\n");
        return 0;
    }
    adcRequested = 1;
    return 1;
}

void Beacon_Reset(uint32_t now) {
    BeaconDetector_Reset(&detector);
    valid = 0;
    fault = !adcRequested;
    monitoring = 0;
    startedAt = lastValidAt = lastReportAt = now;
}

/* Start ADC sample processing for bumper release or post-tower search */
void Beacon_Start(uint32_t now) {
    Beacon_Reset(now);
    monitoring = adcRequested;
    if (monitoring) {
        Beacon_Log("BEACON V4 SCAN START (CONTACT OR SEARCH)\r\n");
        Beacon_Report("START");
    } else {
        Beacon_Log("BEACON V4 SCAN UNAVAILABLE (ADC NOT READY)\r\n");
    }
}

void Beacon_Stop(void) {
    if (monitoring) Beacon_Report("END");
    monitoring = 0;
    valid = 0;
    BeaconDetector_Reset(&detector);
}

void Beacon_Poll(uint32_t now) {
    unsigned int raw;
    BeaconChange change;
    if (!monitoring || !adcRequested || fault) return;
    /* AD_IsNewDataReady is consumed only here; no other code may consume it */
    if ((AD_ActivePins() & BEACON_ADC_PIN) && AD_IsNewDataReady()) {
        raw = AD_ReadADPin(BEACON_ADC_PIN);
        if (raw <= BEACON_ADC_MAX) {
            change = BeaconDetector_Update(&detector, (uint16_t)raw, now);
            valid = 1;
            lastValidAt = now;
            if (change == BeaconFound) Beacon_Log("BEACON FOUND V4\r\n");
            if (change == BeaconLost) Beacon_Log("BEACON LOST V4\r\n");
        }
    }
    if ((uint32_t)(now - lastReportAt) >= (BEACON_BENCH_TEST ? 250u : 100u)) {
        Beacon_Report("SAMPLE");
        lastReportAt = now;
    }
    if ((uint32_t)(now - (valid ? lastValidAt : startedAt)) >= BEACON_ADC_TIMEOUT_MS) {
        valid = 0;
        fault = 1;
        BeaconDetector_Reset(&detector);
        Beacon_Log("BEACON FAULT: no fresh ADC sample on V4\r\n");
    }
}
int Beacon_Valid(void) { return valid && !fault; }
int Beacon_Present(void) { return Beacon_Valid() && detector.present; }
uint16_t Beacon_FilteredMv(void) { return detector.filteredMv; }
