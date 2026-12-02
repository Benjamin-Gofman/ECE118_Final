#ifndef BEACON_DETECTOR_H
#define BEACON_DETECTOR_H
#include <stdint.h>

/* Analog peak-detector output on Uno32 V4 (RB3/AN3), NOT digital W3 */
#define BEACON_ON_MV                1910u
#define BEACON_OFF_MV               1895u
#define BEACON_CONFIRM_MS            100u
#define BEACON_ADC_REFERENCE_MV     3300u
#define BEACON_SAMPLE_MS             10u
#define BEACON_ADC_TIMEOUT_MS       500u
#define BEACON_ADC_MAX             1023u
#if BEACON_OFF_MV >= BEACON_ON_MV || BEACON_ON_MV >= BEACON_ADC_REFERENCE_MV
#error "Require OFF < ON < ADC reference"
#endif

typedef enum { BeaconUnchanged, BeaconFound, BeaconLost } BeaconChange;
typedef struct {
    uint32_t filteredQ8, lastSampleMs, candidateSinceMs;
    uint16_t raw, filteredMv;
    uint8_t initialized, present, qualifying;
} BeaconDetector;

void BeaconDetector_Reset(BeaconDetector *detector);
uint16_t BeaconDetector_Millivolts(uint16_t raw);
BeaconChange BeaconDetector_Update(BeaconDetector *detector, uint16_t raw, uint32_t nowMs);

/* One persistent detector. Navigation's existing 10-ms timer owns polling */
int Beacon_Init(uint32_t now);
void Beacon_Reset(uint32_t now);
void Beacon_Start(uint32_t now);
void Beacon_Stop(void);
void Beacon_Poll(uint32_t now);
int Beacon_Valid(void);
int Beacon_Present(void);
uint16_t Beacon_FilteredMv(void);
#endif
