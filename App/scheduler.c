//========================================================================
//	Hobby Electronics Studio - https://devotee.taobao.com/
//	STM32 quadcopter QQ group 799870988
//	Author: Xiao Liu
//	Phone: 13728698082
//	Email: 1042763631@qq.com
//	Date: 2020-05-17
//	Version 1.0
//========================================================================
//Kit: https://devotee.taobao.com/
//Kit: https://devotee.taobao.com/
//                 Hobby Electronics Studio
//Original license notice
//
//         For educational use only. Commercial use is prohibited and may result in legal action.
//
//
//
#include "ALL_DEFINE.h"
#include "scheduler.h"
#include "ANO_Data_Transfer.h"
#include "WIFI_UFO.h"

volatile loop_t loop;
uint32_t time[10], time_sum;
uint8_t Flow_SSI_CNT, Locat_SSI_CNT, Locat_SSI, Flow_SSI, Locat_Mode;

void Loop_check()
{
    loop.cnt_2ms++;
    loop.cnt_4ms++;
    loop.cnt_6ms++;
    loop.cnt_10ms++;
    loop.cnt_20ms++;
    loop.cnt_50ms++;
    loop.cnt_1000ms++;

    if(loop.check_flag >= 1)
    {
        loop.err_flag++; // 2ms
    }
    else
    {
        loop.check_flag += 1; //Clear this flag at the end of the loop.
    }
}

void main_loop()
{
    if(loop.check_flag >= 1)
    {

        if(loop.cnt_2ms >= 1)
        {
            loop.cnt_2ms = 0;

            Duty_2ms(); //2 ms task
        }
        if(loop.cnt_4ms >= 2)
        {
            loop.cnt_4ms = 0;
            Duty_4ms(); //4 ms task
        }
        if(loop.cnt_6ms >= 3)
        {
            loop.cnt_6ms = 0;
            Duty_6ms(); //6 ms task
        }
        if(loop.cnt_10ms >= 5)
        {
            loop.cnt_10ms = 0;
            Duty_10ms(); //10 ms task
        }
        if(loop.cnt_20ms >= 10)
        {
            loop.cnt_20ms = 0;
            Duty_20ms(); //20 ms task
        }
        if(loop.cnt_50ms >= 25)
        {
            loop.cnt_50ms = 0;
            Duty_50ms(); //50 ms task
        }
        if(loop.cnt_1000ms >= 500)
        {
            loop.cnt_1000ms = 0;
            Duty_1000ms(); //1000 ms task
        }
        loop.check_flag = 0; //Mark the loop complete.
    }
}

/////////////////////////////////////////////////////////
void Duty_2ms()
{
    time[0] = GetSysTime_us();

    MpuGetData();             //Read gyro samples.
    FlightPidControl(0.002f); /// Attitude control
    MotorControl();
    pwm_guard(); //Motor control

    time[0] = GetSysTime_us() - time[0];
}

//////////////////////////////////////////////////////////
void Duty_4ms()
{
    time[1] = GetSysTime_us();

#if RECEIVER_TYPE == RX_NRF24
    ANO_NRF_Check_Event();  //Poll radio.
    ANO_DT_Data_Exchange(); //Return telemetry to the controller.
    Rc_Connect();           //Decode RC channels
#else
    serial_receiver_poll();
#endif
    time[1] = GetSysTime_us() - time[1];
}

//////////////////////////////////////////////////////////
void Duty_6ms()
{
    time[2] = GetSysTime_us();

    GetAngle(&MPU6050, &Angle, 0.006f); //Update attitude.

    time[2] = GetSysTime_us() - time[2];
}

/////////////////////////////////////////////////////////
void Duty_10ms()
{
    time[3] = GetSysTime_us();

    RC_Analy(); //Process RC commands.

    time[3] = GetSysTime_us() - time[3];
}

/////////////////////////////////////////////////////////
void Duty_20ms()
{
    time[4] = GetSysTime_us();

    ANTO_polling(); //Send ANO telemetry over the ST-LINK virtual COM port.

    time[4] = GetSysTime_us() - time[4];
}

//////////////////////////////////////////////////////////
void Duty_50ms()
{
    time[5] = GetSysTime_us();

    PilotLED(); //Refresh LEDs.

    Flag_Check(); //Sensor status flags

    time[5] = GetSysTime_us() - time[5];
}

/////////////////////////////////////////////////////////////
void Duty_1000ms()
{
    uint8_t i;
    NRF_SSI = NRF_SSI_CNT; //Radio packet count
    NRF_SSI_CNT = 0;

    WIFI_SSI = WIFI_SSI_CNT; //Reserved Wi-Fi packet count
    WIFI_SSI_CNT = 0;

    Locat_SSI = Locat_SSI_CNT; //Reserved vision position update rate
    Locat_SSI_CNT = 0;

    Flow_SSI = Flow_SSI_CNT; //Reserved optical flow update rate
    Flow_SSI_CNT = 0;

    //Reserved vision module detection
    if(Locat_SSI > 10)
    {
        Locat_Err = 0;
    }
    else
    {
        Locat_Mode = 0, Locat_Err = 1;
    }

    //Reserved optical flow module detection
    if(Flow_SSI > 10)
    {
        Flow_Err = 0;
    }
    else
    {
        Flow_Err = 1;
    }

    time_sum = 0;
    for(i = 0; i < 6; i++)
    {
        time_sum += time[i];
    }
}

//////////////////////////end///////////////////////////////////////////