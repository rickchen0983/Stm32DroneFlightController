#include "ALL_DEFINE.h"
#include "motor.h"

#if MOTOR_TYPE == MOTOR_BRUSHED
#include "brushed.h"
#define MOTOR_IDLE BRUSHED_IDLE
#else
#include "brushless.h"
#define MOTOR_IDLE ESC_IDLE_US
#endif

static volatile uint32_t last_rc, last_loop;
static volatile int valid_rc;
static volatile uint8_t pulse_started;

static void outputs_off(void)
{
    pulse_started = 0;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    // PB3 has a board pull-up. Hold low even when the timer is gated.
    GPIOB->BRR = 1u << 3;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (1u << 6);
    TIM2->CCER = 0;
    PWM0 = PWM1 = PWM2 = PWM3 = 0;
}

void pwm_stop(void)
{
    outputs_off();
#if RECEIVER_TYPE != RX_NRF24
    serial_receiver_reset();
#endif
    valid_rc = 0;
    ALL_flag.unlock = 0;
}

void pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
    pwm_stop();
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

void radio_received(void)
{
    radio_received_at(SysTick_count);
}

uint8_t radio_link_valid(void)
{
    return valid_rc && SysTick_count - last_rc <= 100u;
}

void radio_received_at(uint32_t ms)
{
    last_rc = ms;
    valid_rc = 1;
}

static void commit_outputs(void)
{
    last_loop = SysTick_count;
    if(MPU_Err || NRF_Err || !valid_rc || last_loop - last_rc > 100u)
    {
        pwm_stop();
        return;
    }
    if(ALL_flag.unlock != 1)
    {
        outputs_off();
        return;
    }

    if(!pulse_started)
    {
        // Load a known idle value before enabling either timer output.
        PWM0 = PWM1 = PWM2 = PWM3 = MOTOR_IDLE;
        TIM1->EGR = TIM2->EGR = TIM_EGR_UG;
#if MOTOR_TYPE == MOTOR_BRUSHLESS_PWM
        brushless_start(last_loop);
#endif
        pulse_started = 1;
    }

#if MOTOR_TYPE == MOTOR_BRUSHED
    brushed_write(motor);
#else
    if(!brushless_write(motor, Remote.thr, last_loop))
    {
        pwm_stop();
        return;
    }
#endif
#if ENABLE_MOTORS
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM2->CCER = TIM_CCER_CC2E;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (2u << 6);
#endif
}

void pwm_guard(void)
{
    // Keep the SysTick stop path from racing the final output enable.
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    commit_outputs();
    __set_PRIMASK(mask);
}

void motor_watchdog_start(void)
{
    last_loop = SysTick_count;
}

void motor_watchdog_tick(void)
{
    if(SysTick_count - last_loop > 10 || SysTick_count - last_rc > 100)
    {
        pwm_stop();
    }
}

uint8_t motor_outputs_enabled(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) && (TIM2->CCER & TIM_CCER_CC2E);
}

uint8_t motor_command_active(void)
{
    return PWM0 > MOTOR_IDLE || PWM1 > MOTOR_IDLE || PWM2 > MOTOR_IDLE || PWM3 > MOTOR_IDLE;
}
