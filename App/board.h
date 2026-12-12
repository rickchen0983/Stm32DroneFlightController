#pragma once
#include "stm32l4xx.h"
#include <stdint.h>
#include <stddef.h>
#include "receiver_config.h"
#include "motor.h"
void board_leds(void);
void board_motor_pins(void);
#define BYTE0(x) (((const volatile uint8_t *)&(x))[0])
#define BYTE1(x) (((const volatile uint8_t *)&(x))[1])
#define BYTE2(x) (((const volatile uint8_t *)&(x))[2])
#define BYTE3(x) (((const volatile uint8_t *)&(x))[3])
extern float voltage;
