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
#include "ALL_DEFINE.h"
#include "lcd_status.h"
#include "ALL_DATA.h"
#include "LED.h"
#include "Uart1.h"

#include "ANO_Data_Transfer.h"

volatile uint32_t SysTick_count; //System tick counter
volatile uint8_t spl_flag;       //System tick counter
_st_Mpu MPU6050;                 //MPU6050 samples
_st_Mag AK8975;
_st_AngE Angle;    //Current attitude
_st_Remote Remote; //RC channels

volatile uint32_t ST_CpuID;

_st_ALL_flag ALL_flag; //System flags including arming status

_st_FlightData FlightData;
//Flight controller command
st_Command Command;

PidObject pidRateX; //Inner PID loop
PidObject pidRateY;
PidObject pidRateZ;

PidObject pidPitch; //Outer PID loop
PidObject pidRoll;
PidObject pidYaw;

PidObject pidHeightRate;
PidObject pidHeightHigh;

PidObject Flow_PosPid_x; //Outer optical flow loop
PidObject Flow_PosPid_y;

PidObject Flow_SpeedPid_x; //Inner optical flow loop
PidObject Flow_SpeedPid_y;

_st_IMU IMU;

void pid_param_Init(void); //Set PID defaults here. Runtime changes are not saved across resets.

//Read the device ID.
void GetLockCode(void)
{
    ST_CpuID = *(volatile uint32_t *)(UID_BASE); //Low word of the unique device ID
}

///////////////Initialize board and application//////////////////////////////////
void ALL_Init(void)
{
    LEDInit();
    USART3_Config(500000);
    IIC_Init();
    pid_param_Init();
    pwm_init();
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

void pid_param_Init(void)
{

    //////////////////Inner rate loop gains///////////////////////

    pidRateX.kp = 1.7f;
    pidRateY.kp = 1.7f;
    pidRateZ.kp = 3.0f;

    pidRateX.ki = 0.0f;
    pidRateY.ki = 0.0f;
    pidRateZ.ki = 0.0f;

    pidRateX.kd = 0.08f;
    pidRateY.kd = 0.08f;
    pidRateZ.kd = 0.5f;

    /////////////Outer angle loop gains///////////////////////////

    pidPitch.kp = 7.0f;
    pidRoll.kp = 7.0f;
    pidYaw.kp = 7.0f;

    pidPitch.ki = 0.0f;
    pidRoll.ki = 0.0f;
    pidYaw.ki = 0.0f;

    pidPitch.kd = 0.0f;
    pidRoll.kd = 0.0f;
    pidYaw.kd = 0.0f;

    //Inner velocity gains
    pidHeightRate.kp = 0.0f; //
    pidHeightRate.ki = 0.0f;
    pidHeightRate.kd = 0.0f;
    //Outer loop gains
    pidHeightHigh.kp = 0.0f; //
    pidHeightHigh.ki = 0.0f;
    pidHeightHigh.kd = 0.0f; //

    /////////////////////////////////////////////////////////////////////

    //X optical flow velocity gains

    Flow_SpeedPid_x.kp = 0.0f; //Proportional
    Flow_SpeedPid_x.ki = 0.0f; //Integral
    Flow_SpeedPid_x.kd = 0.0f; //Derivative

    //X optical flow position gains

    Flow_PosPid_x.kp = 0.0f; //Proportional
    Flow_PosPid_x.ki = 0.0f; //Integral
    Flow_PosPid_x.kd = 0.0f; //Derivative

    //////////////////////////////////////////////////////////

    //Y optical flow velocity gains

    Flow_SpeedPid_y.kp = 0.0f; //Proportional
    Flow_SpeedPid_y.ki = 0.0f; //Integral
    Flow_SpeedPid_y.kd = 0.0f; //Derivative

    //Y optical flow position gains

    Flow_PosPid_y.kp = 0.0f; //Proportional
    Flow_PosPid_y.ki = 0.0f; //Integral
    Flow_PosPid_y.kd = 0.0f; //Derivative

    Command.FlightMode = NORMOL; //Start in attitude mode.
}
