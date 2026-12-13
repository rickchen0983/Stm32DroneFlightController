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
#include "Mid_Definitions.h"
#include "scheduler.h"
#include "control.h"
#include "Mid_ANO_DataTransfer.h"
#include "Mid_WiFi_UFO.h"

volatile loop_t loop;
uint32_t time[10], time_sum;
uint8_t Flow_SSI_CNT, Locat_SSI_CNT, Locat_SSI, Flow_SSI, Locat_Mode;

// Called by SysTick every 2 ms.
void Loop_check(void)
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
        loop.err_flag++; // The previous tick is still pending.
    }
    else
    {
        loop.check_flag += 1;
    }
}

// Dispatch due tasks in the foreground.
void main_loop(void)
{
    if(loop.check_flag >= 1)
    {
        if(loop.cnt_2ms >= 1)
        {
            loop.cnt_2ms = 0;
            task_run_flight_control(); // Every 2 ms.
        }
        if(loop.cnt_4ms >= 2)
        {
            loop.cnt_4ms = 0;
            task_poll_receiver(); // Every 4 ms.
        }
        if(loop.cnt_6ms >= 3)
        {
            loop.cnt_6ms = 0;
            task_estimate_attitude(); // Every 6 ms.
        }
        if(loop.cnt_10ms >= 5)
        {
            loop.cnt_10ms = 0;
            task_apply_rc_commands(); // Every 10 ms.
        }
        if(loop.cnt_20ms >= 10)
        {
            loop.cnt_20ms = 0;
            task_service_ano_telemetry(); // Every 20 ms.
        }
        if(loop.cnt_50ms >= 25)
        {
            loop.cnt_50ms = 0;
            task_update_leds_and_flags(); // Every 50 ms.
        }
        if(loop.cnt_1000ms >= 500)
        {
            loop.cnt_1000ms = 0;
            task_update_diagnostics(); // Every 1000 ms.
        }
        loop.check_flag = 0;
    }
}

// Every 2 ms. Read the IMU, run PID control and update motor commands.
void task_run_flight_control(void)
{
    time[0] = GetSysTime_us();

    MpuGetData();
    FlightPidControl(0.002f);
    MotorControl();
    pwm_guard();

    time[0] = GetSysTime_us() - time[0];
}

// Every 4 ms. Poll the receiver and decode incoming frames.
void task_poll_receiver(void)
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

// Every 6 ms. Estimate attitude from the latest IMU samples.
void task_estimate_attitude(void)
{
    time[2] = GetSysTime_us();

    GetAngle(&MPU6050, &Angle, 0.006f); //Update attitude.

    time[2] = GetSysTime_us() - time[2];
}

// Every 10 ms. Apply fresh RC commands to the flight controls.
void task_apply_rc_commands(void)
{
    time[3] = GetSysTime_us();

    RC_Analy(); //Process RC commands.

    time[3] = GetSysTime_us() - time[3];
}

// Every 20 ms. Service ANO telemetry over the ST-LINK virtual COM port.
void task_service_ano_telemetry(void)
{
    time[4] = GetSysTime_us();

    ANTO_polling();

    time[4] = GetSysTime_us() - time[4];
}

// Every 50 ms. Refresh the LEDs and sensor status flags.
void task_update_leds_and_flags(void)
{
    time[5] = GetSysTime_us();

    PilotLED();
    Flag_Check();

    time[5] = GetSysTime_us() - time[5];
}

// Every 1000 ms. Collect link statistics, check module activity and total task times.
void task_update_diagnostics(void)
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
