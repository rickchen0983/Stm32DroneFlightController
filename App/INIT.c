//========================================================================
//	Hobby Electronics Studio - https://devotee.taobao.com/
//	STM32 quadcopter QQ group 810149456
//	Author: Xiao Liu
//	Phone: 13728698082
//	Email: 1042763631@qq.com
//	Date: 2018-05-17
//	Version 1.0
//========================================================================
//Kit: https://devotee.taobao.com/
//                 Hobby Electronics Studio
//Original license notice
//
//         For educational use only. Commercial use is prohibited and may result in legal action.
//
//
//
#define CONFIG_DEFINE_PID_DEFAULTS
#include "config.h"
#undef CONFIG_DEFINE_PID_DEFAULTS
#include "Mid_Definitions.h"
#include "INIT.h"
#include "Driver_LCD_Status.h"
#include "Mid_FlightData.h"
#include "Driver_LED.h"
#include "Driver_UART1.h"

#include "Mid_ANO_DataTransfer.h"

///////////////Initialize board and application//////////////////////////////////
void ALL_Init(void)
{
    LEDInit();
    USART3_Config(500000);
    IIC_Init();
    ANO_DT_SetRestoreHandler(pid_param_Init);
    pid_param_Init();
    pwm_init();
    // Show BOOT only if the display is ready. Startup can continue without the LCD.
    if(lcd_init())
    {
        lcd_show(LCD_BOOT);
        delay_ms(500); // Startup only, before calibration and scheduling.
    }
    MpuInit();
#if RECEIVER_TYPE == RX_NRF24
    NRF24L01_init();
#else
    serial_receiver_init();
#endif
    spl_flag = 0;
    SPL_Err = 1;
}

static void set_pid_gains(PidObject *pid, const PidGains *gains)
{
    pid->kp = gains->kp;
    pid->ki = gains->ki;
    pid->kd = gains->kd;
}

// Called at startup and by the ANO restore-defaults command.
void pid_param_Init(void)
{
    set_pid_gains(&pidRateX, &pidDefaults.rateRoll);
    set_pid_gains(&pidRateY, &pidDefaults.ratePitch);
    set_pid_gains(&pidRateZ, &pidDefaults.rateYaw);
    set_pid_gains(&pidRoll, &pidDefaults.angleRoll);
    set_pid_gains(&pidPitch, &pidDefaults.anglePitch);
    set_pid_gains(&pidYaw, &pidDefaults.angleYaw);
    set_pid_gains(&pidHeightRate, &pidDefaults.heightRate);
    set_pid_gains(&pidHeightHigh, &pidDefaults.heightPosition);
    set_pid_gains(&Flow_SpeedPid_x, &pidDefaults.flowSpeedX);
    set_pid_gains(&Flow_SpeedPid_y, &pidDefaults.flowSpeedY);
    set_pid_gains(&Flow_PosPid_x, &pidDefaults.flowPositionX);
    set_pid_gains(&Flow_PosPid_y, &pidDefaults.flowPositionY);

    Command.FlightMode = NORMOL; //Start in attitude mode.
}
