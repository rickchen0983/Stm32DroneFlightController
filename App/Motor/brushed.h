#pragma once
#include <stdint.h>

#define BRUSHED_IDLE 0u
void brushed_init(void);
void brushed_write(const int16_t command[4]);
