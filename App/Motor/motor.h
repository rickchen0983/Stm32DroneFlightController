#pragma once
#include <stdint.h>
#include "motor_config.h"

void pwm_init(void);
void pwm_stop(void);
void pwm_guard(void);
void radio_received(void);
void radio_received_at(uint32_t ms);
uint8_t radio_link_valid(void);
void motor_watchdog_start(void);
void motor_watchdog_tick(void);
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
