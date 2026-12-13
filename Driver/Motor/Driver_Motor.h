#pragma once
#include <stdint.h>
#include "config.h"

void motor_driver_clock(void);
void motor_driver_init(void);
void motor_driver_off(void);
void motor_driver_idle(uint32_t now);
uint8_t motor_driver_write(const int16_t command[4], uint16_t throttle, uint32_t now);
uint8_t motor_outputs_enabled(void);
uint8_t motor_command_active(void);

static inline uint32_t motor_limit(int16_t command)
{
    if(command < 0)
    {
        return 0u;
    }
    if(command > 1000)
    {
        return 1000u;
    }
    return (uint32_t)command;
}
