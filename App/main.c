#include "INIT.h"
#include "Mid_Definitions.h"
#include "Driver_LCD_Status.h"
#include "scheduler.h"

static volatile int running;

void SysTick_Handler(void)
{
    SysTick_count++;
    if(!running)
    {
        return;
    }
    motor_watchdog_tick();
    if(!(SysTick_count & 1))
    {
        Loop_check();
    }
}

static void report(const char *s)
{
    while(*s)
    {
        USART3_Send1(*s++);
    }
}

int main(void)
{
    board_init();
    ALL_Init();
    if(MPU_Err || NRF_Err)
    {
        pwm_stop();
        for(;;)
        {
            fLED_L();
            lcd_fault(MPU_Err, NRF_Err);
            aLED_Toggle();
            report(MPU_Err ? "MPU6050 FAIL  " : "MPU6050 OK  ");
#if RECEIVER_TYPE == RX_NRF24
            report(NRF_Err ? "NRF24 FAIL\r\n" : "NRF24 OK\r\n");
#else
            report("Serial receiver mode\r\n");
#endif
            delay_ms(500);
        }
    }
    board_vcp_flush();
    motor_watchdog_start();
    // Check the display on the first loop, then every 50 ms. The LCD hardware refreshes independently.
    uint32_t last_display = SysTick_count - 50u;
    running = 1;
    for(;;)
    {
        main_loop();
        if(SysTick_count - last_display >= 50u)
        {
            last_display = SysTick_count;
            lcd_update(radio_link_valid(), ALL_flag.unlock == 1, motor_outputs_enabled(), motor_command_active());
        }
        uint8_t v;
        if(board_vcp_read(&v))
        {
            ANO_DT_Data_Receive_Prepare(v);
        }
        if(MPU_Err || NRF_Err)
        {
            pwm_stop();
            fLED_L();
            for(;;)
            {
                lcd_fault(MPU_Err, NRF_Err);
                report("Runtime sensor or radio fault. Reset required.\r\n");
                delay_ms(500);
            }
        }
    }
}

// ST startup calls newlib constructors. No hosted CRT startup is linked.
void _init(void)
{
}
