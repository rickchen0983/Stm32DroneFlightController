#include "Driver_Board.h"
#include "Driver_Motor_PWM.h"

#if !MOTOR_IS_DSHOT
#if MOTOR_TYPE == MOTOR_BRUSHED
#include "Driver_Motor_Brushed.h"
#define MOTOR_IDLE BRUSHED_IDLE
#else
#include "Driver_Motor_Brushless.h"
#define MOTOR_IDLE ESC_IDLE_US
#endif

void motor_driver_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    // PB3 has a board pull-up. Hold low even when the timer is gated.
    GPIOB->BRR = 1u << 3;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (1u << 6);
    TIM2->CCER = 0;
    PWM0 = PWM1 = PWM2 = PWM3 = 0;
}

void motor_driver_clock(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
}

void motor_driver_init(void)
{
#if MOTOR_TYPE == MOTOR_BRUSHED
    brushed_init();
#else
    brushless_init();
#endif
    TIM1->CCMR1 = TIM2->CCMR1 = 0x6800; // CH2 PWM1, preload
    TIM1->CCMR2 = 0x6868;
    // CH2N alone follows OC2REF (CC2E=0, CC2NE=1, active high).
    TIM1->CCER = TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM1->EGR = TIM2->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM2->CR1 = TIM_CR1_CEN;
    board_motor_pins();
}

void motor_driver_idle(uint32_t now)
{
    PWM0 = PWM1 = PWM2 = PWM3 = MOTOR_IDLE;
    TIM1->EGR = TIM2->EGR = TIM_EGR_UG;
#if MOTOR_TYPE == MOTOR_BRUSHLESS_PWM
    brushless_start(now);
#else
    (void)now;
#endif
}

uint8_t motor_driver_write(const int16_t command[4], uint16_t throttle, uint32_t now)
{
#if MOTOR_TYPE == MOTOR_BRUSHED
    (void)throttle;
    (void)now;
    brushed_write(command);
#else
    if(!brushless_write(command, throttle, now))
    {
        return 0;
    }
#endif
#if ENABLE_MOTORS
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM2->CCER = TIM_CCER_CC2E;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (2u << 6);
#endif
    return 1;
}

uint8_t motor_outputs_enabled(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) && (TIM2->CCER & TIM_CCER_CC2E);
}

uint8_t motor_command_active(void)
{
    return PWM0 > MOTOR_IDLE || PWM1 > MOTOR_IDLE || PWM2 > MOTOR_IDLE || PWM3 > MOTOR_IDLE;
}

#endif
