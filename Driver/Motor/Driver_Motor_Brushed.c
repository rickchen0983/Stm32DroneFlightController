#include "Driver_Board.h"
#include "Driver_Motor_PWM.h"
#include "Driver_Motor_Brushed.h"

#if MOTOR_TYPE == MOTOR_BRUSHED
void brushed_init(void)
{
    // 72 MHz / 4 / 1000 = 18 kHz. One count is 0.1 percent duty.
    TIM1->PSC = TIM2->PSC = 3u;
    TIM1->ARR = TIM2->ARR = 999u;
}

void brushed_write(const int16_t command[4])
{
    PWM0 = motor_limit(command[0]);
    PWM1 = motor_limit(command[1]);
    PWM2 = motor_limit(command[2]);
    PWM3 = motor_limit(command[3]);
}
#endif
