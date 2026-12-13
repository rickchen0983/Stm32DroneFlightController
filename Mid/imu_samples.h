#pragma once
#include <stdint.h>

extern int16_t MpuOffset[6];
int8_t MpuInit(void);
void MpuGetData(void);
void MpuGetOffset(void);
