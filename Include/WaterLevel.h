#ifndef _WATER_LEVEL_H_
#define _WATER_LEVEL_H_ 
#include "Common.h"

void ReadWaterLevel(void *arg);

void ReadWaterLevelper5min(void *arg);

uint32_t GetCurrentWaterLevel();

int WaterLevelRecProc(KFIFO_ID pData);

#endif


