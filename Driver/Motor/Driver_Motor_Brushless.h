#pragma once
#include <stdint.h>

#define ESC_IDLE_US 1000u
void brushless_init(void);
void brushless_start(uint32_t now);
uint8_t brushless_check_hold(uint16_t throttle, uint32_t now);
uint8_t brushless_write(const int16_t command[4], uint16_t throttle, uint32_t now);
