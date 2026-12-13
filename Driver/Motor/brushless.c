#include "board.h"
#include "motor_pwm.h"
#include "brushless.h"

#if MOTOR_TYPE == MOTOR_BRUSHLESS_PWM
static uint32_t idle_since;
static uint8_t esc_ready;

void brushless_init(void)
{
    // 72 MHz / 72 = 1 MHz. A 20 ms frame gives 50 Hz.
    TIM1->PSC = TIM2->PSC = 71u;
    TIM1->ARR = TIM2->ARR = 19999u;
}

void brushless_start(uint32_t now)
{
    idle_since = now;
    esc_ready = 0;
}

uint8_t brushless_write(const int16_t command[4], uint16_t throttle, uint32_t now)
{
    // Reject a throttle rise during the idle hold instead of queuing it.
    if(!esc_ready)
    {
        if(throttle < 950 || throttle > 1050)
        {
            return 0;
        }

        if((now - idle_since) >= ESC_HOLD_MS)
        {
            esc_ready = 1;
        }
        else
        {
            esc_ready = 0;
        }
    }
    if(!esc_ready || throttle <= 1050)
    {
        PWM0 = PWM1 = PWM2 = PWM3 = ESC_IDLE_US;
        return 1;
    }

    PWM0 = ESC_IDLE_US + motor_limit(command[0]);
    PWM1 = ESC_IDLE_US + motor_limit(command[1]);
    PWM2 = ESC_IDLE_US + motor_limit(command[2]);
    PWM3 = ESC_IDLE_US + motor_limit(command[3]);
    return 1;
}
#endif
