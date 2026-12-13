#include "Mid_Definitions.h"
#include "Mid_Motor.h"

#include "Driver_Motor.h"

static volatile uint32_t last_rc, last_loop;
static volatile int valid_rc;
static volatile uint8_t pulse_started;

static void outputs_off(void)
{
    pulse_started = 0;
    motor_driver_off();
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
    motor_driver_clock();
    pwm_stop();
    motor_driver_init();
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
        motor_driver_idle(last_loop);
        pulse_started = 1;
    }

    if(!motor_driver_write(motor, Remote.thr, last_loop))
    {
        pwm_stop();
    }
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
