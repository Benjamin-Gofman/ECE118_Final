#ifndef SIM_AD_H
#define SIM_AD_H
#include "BOARD.h"
#define AD_PORTV4 (1u << 1)
char AD_AddPins(unsigned int pins);
unsigned int AD_ActivePins(void);
char AD_IsNewDataReady(void);
unsigned int AD_ReadADPin(unsigned int pin);
#endif
