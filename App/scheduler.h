#ifndef SCHEDULER_H
#define SCHEDULER_H

#include "Driver_Board.h"

typedef struct
{
    uint8_t check_flag;
    uint16_t err_flag;
    int16_t cnt_2ms;
    int16_t cnt_4ms;
    int16_t cnt_6ms;
    int16_t cnt_10ms;
    int16_t cnt_20ms;
    int16_t cnt_50ms;
    int16_t cnt_1000ms;
} loop_t;

void main_loop(void);
void Loop_check(void);
void task_run_flight_control(void);
void task_poll_receiver(void);
void task_estimate_attitude(void);
void task_apply_rc_commands(void);
void task_service_ano_telemetry(void);
void task_update_leds_and_flags(void);
void task_update_diagnostics(void);
#endif
