#pragma once
#include "Driver_Motor.h"

#if MOTOR_IS_DSHOT
#define DSHOT_BITS 16u
#define DSHOT_SLOTS (DSHOT_BITS + 2u)
#define DSHOT_TIMER_HZ 72000000u
#if MOTOR_TYPE == MOTOR_DSHOT300
#define DSHOT_BITRATE 300000u
#else
#define DSHOT_BITRATE 600000u
#endif
#define DSHOT_TICKS (DSHOT_TIMER_HZ / DSHOT_BITRATE)
#define DSHOT_ZERO_TICKS (DSHOT_TICKS * 3u / 8u)
#define DSHOT_ONE_TICKS (DSHOT_TICKS * 6u / 8u)

typedef struct
{
    uint32_t tim1[DSHOT_SLOTS][3];
    uint32_t tim2[DSHOT_SLOTS];
} DshotFrame;

uint16_t dshot_packet(int16_t command);
uint8_t dshot_encode(volatile DshotFrame *frame, const int16_t command[4], uint16_t throttle);
#endif
