#pragma once
#include "stm32l4xx.h"
#include <stdint.h>
#include <stddef.h>
#include "receiver_config.h"
void board_leds(void);
void pwm_init(void);
void pwm_stop(void);
void pwm_guard(void);
void radio_received(void);
void radio_received_at(uint32_t ms);
uint8_t radio_link_valid(void);
#define BYTE0(x) (((const volatile uint8_t *)&(x))[0])
#define BYTE1(x) (((const volatile uint8_t *)&(x))[1])
#define BYTE2(x) (((const volatile uint8_t *)&(x))[2])
#define BYTE3(x) (((const volatile uint8_t *)&(x))[3])
extern float voltage;

// Bench build. Keep disabled while validating wiring and timing.
#define ENABLE_MOTORS 0
