#pragma once
#include <stdint.h>
#include "motor_config.h"

void motor_pwm_clock(void);
void motor_pwm_init(void);
void motor_pwm_off(void);
void motor_pwm_idle(uint32_t now);
uint8_t motor_pwm_write(const int16_t command[4], uint16_t throttle, uint32_t now);
uint8_t motor_outputs_enabled(void);
uint8_t motor_command_active(void);

#define PWM0 TIM1->CCR2
#define PWM1 TIM1->CCR3
#define PWM2 TIM1->CCR4
#define PWM3 TIM2->CCR2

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
