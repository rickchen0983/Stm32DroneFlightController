#pragma once
#include <stdint.h>
#include "receiver_config.h"

// A decoder instance belongs to one byte stream. No peripheral access here.
typedef struct
{
    uint8_t data[64];
    uint8_t used;
    uint16_t channel[14];
} RcDecoder;

typedef enum
{
    RX_PENDING,
    RX_CHANNELS,
    RX_FAILSAFE,
    RX_INVALID
} RcResult;
