/******************** (C) COPYRIGHT   ANO Tech ***************************

*****************************************************************************/
#include "Mid_ANO_DataTransfer.h"
#include "Mid_FlightData.h"
#include "Mid_NRF24L01.h"
#include "Driver_SPI.h"
#include <string.h>
#include "Driver_LED.h"
#include "Mid_ANO_DT.h"
#include "Mid_Receiver.h"

dt_flag_t f;              //Pending transmissions
uint8_t data_to_send[50]; //Transmit buffer

uint8_t ult_ok, Locat_Err, Flow_Err;

//Common protocol transmit function
//Select the transport for this board here.

void ANO_DT_Send_Data(uint8_t *dataToSend, uint8_t length)
{
    //	switch(flag.NS)
    //	{
    //		case 1:// Radio controller connected
    ANO_NRF_TxPacket_AP(dataToSend, length);
    //		break;
    //
    //		case 3:// Bluetooth connected
    ////			ANO_UART3_Put_Buf(dataToSend,length);
    //		break;
    //
    ////		default:break;
    //	}
    //	Usb_Hid_Adddata(dataToSend,length);
    //	Usb_Hid_Send();
}

///////////////////////////////////////////////////////////////////////////////////////
////Schedule telemetry by counting calls to Data_Exchange.
////This port calls Data_Exchange every 4 ms.
uint8_t cnt = 0, yaw_lock = 0, Send_Check = 0;

void ANO_DT_Data_Exchange(void) //Send telemetry to the host through the controller.
{
    if(Send_Check)
    {
        Send_Check = 0;
        ANO_DT_Send_Data(data_to_send, 7);
    }
    else if(f.send_pid) ///Host requests PID settings
    {
        cnt++;
        switch(cnt)
        {
            case 1:
                ANO_DT_Send_PID(1, pidRateX.kp * 1000, pidRateX.ki * 1000, pidRateX.kd * 1000, pidRateY.kp * 1000,
                                pidRateY.ki * 1000, pidRateY.kd * 1000, pidRateZ.kp * 1000, pidRateZ.ki * 1000,
                                pidRateZ.kd * 1000);
                break;
            case 2:
                ANO_DT_Send_PID(2, pidRoll.kp * 1000, pidRoll.ki * 1000, pidRoll.kd * 1000, pidPitch.kp * 1000,
                                pidPitch.ki * 1000, pidPitch.kd * 1000, pidYaw.kp * 1000, pidYaw.ki * 1000,
                                pidYaw.kd * 1000);
                //			cnt = 0;	f.send_pid = 0;
                break;
            case 3:
                ANO_DT_Send_PID(3, pidHeightRate.kp * 1000, pidHeightRate.ki * 1000, pidHeightRate.kd * 1000,
                                pidHeightHigh.kp * 1000, pidHeightHigh.ki * 1000, pidHeightHigh.kd * 1000,
                                Flow_SpeedPid_x.kp * 1000, Flow_SpeedPid_x.ki * 1000, Flow_SpeedPid_x.kd * 1000);
                //cnt = 0;	f.send_pid = 0;
                break;
            case 4:
                ANO_DT_Send_PID(4, Flow_PosPid_x.kp * 1000, Flow_PosPid_x.ki * 1000, Flow_PosPid_x.kd * 1000,
                                Flow_SpeedPid_y.kp * 1000, Flow_SpeedPid_y.ki * 1000, Flow_SpeedPid_y.kd * 1000,
                                Flow_PosPid_y.kp * 1000, Flow_PosPid_y.ki * 1000, Flow_PosPid_y.kd * 1000);
                cnt = 0;
                f.send_pid = 0;
                break;
        }
    }
    else if(f.send_version) //Host requests firmware version
    {
        f.send_version = 0;
        //ANO_DT_Send_Version(1,ANO_Param.hardware,ANO_Param.software,510,0);
    }
    else
    {
        cnt++;
        switch(cnt)
        {
            case 1:
                ANO_DT_Send_Status(-Angle.roll, Angle.pitch, -Angle.yaw, 0, ALL_flag.slock_flag, ALL_flag.unlock); //
                break;
            case 2:
                ANO_DT_Send_Senser(MPU6050.accX, MPU6050.accY, MPU6050.accZ, MPU6050.gyroX, MPU6050.gyroY,
                                   MPU6050.gyroZ, 0, 0, 0); //
                break;
            case 3:
                ANO_DT_Send_RCData(Remote.thr, Remote.yaw, Remote.roll, Remote.pitch, Remote.AUX1, Remote.AUX2,
                                   Remote.AUX3, Remote.AUX4, NRF_SSI, Remote.AUX6);
                break;
            case 4:
                ANO_DT_Send_Power(voltage / 10, Remote.AUX5, 1, NRF_SSI, test_flag,
                                  set_flag); //cnt = 0;  // Voltage and current
                break;
            case 5:
                ANO_DT_Send_Senser2(0, 0); //cnt = 0; // Altitude
                break;
            case 6:
                ANO_DT_Send_speed(0, 0, 0);
                cnt = 0; //Optical flow
                break;
        }
    }
}

///////////////////////////////////////////////////////////////////////////////////////
////Validate the complete frame before decoding it.
////Process the command after validation.
////Called by Data_Receive_Prepare.

extern uint16_t save_pid_en;

void ANO_DT_Send_Version(uint8_t hardware_type, uint16_t hardware_ver, uint16_t software_ver, uint16_t protocol_ver,
                         uint16_t bootloader_ver)
{
    uint8_t _cnt = 0;
    uint8_t sum = 0;
    uint8_t i;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x00;
    data_to_send[_cnt++] = 0;

    data_to_send[_cnt++] = hardware_type;
    data_to_send[_cnt++] = BYTE1(hardware_ver);
    data_to_send[_cnt++] = BYTE0(hardware_ver);
    data_to_send[_cnt++] = BYTE1(software_ver);
    data_to_send[_cnt++] = BYTE0(software_ver);
    data_to_send[_cnt++] = BYTE1(protocol_ver);
    data_to_send[_cnt++] = BYTE0(protocol_ver);
    data_to_send[_cnt++] = BYTE1(bootloader_ver);
    data_to_send[_cnt++] = BYTE0(bootloader_ver);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }
    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Speed(float x_s, float y_s, float z_s)
{
    uint8_t _cnt = 0;
    volatile int16_t _temp;
    uint8_t sum = 0;
    uint8_t i;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x0B;
    data_to_send[_cnt++] = 0;

    _temp = (int)(0.1f * x_s);
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = (int)(0.1f * y_s);
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = (int)(0.1f * z_s);
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }
    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Location(void)
{
    uint8_t _cnt = 0;
    uint8_t sum = 0;
    uint8_t i;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x32;
    data_to_send[_cnt++] = 0;

    data_to_send[_cnt++] = 0;

    //	_temp = (int16_t)(-Rol_Data*100);
    //	data_to_send[_cnt++]=BYTE1(_temp);
    //	data_to_send[_cnt++]=BYTE0(_temp);
    //
    //	_temp = (int16_t)(Pit_Data*100);
    //	data_to_send[_cnt++]=BYTE1(_temp);
    //	data_to_send[_cnt++]=BYTE0(_temp);

    //	_temp = (int16_t)(Line_Angle*100);
    //	data_to_send[_cnt++]=BYTE1(_temp);
    //	data_to_send[_cnt++]=BYTE0(_temp);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }

    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Status(float angle_rol, float angle_pit, float angle_yaw, int32_t alt, uint8_t fly_model,
                        uint8_t armed)
{
    uint8_t _cnt = 0;
    volatile int16_t _temp;
    volatile int32_t _temp2 = alt;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x01;
    data_to_send[_cnt++] = 0;

    _temp = (int)(angle_rol * 100);
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = (int)(angle_pit * 100);
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = (int)(angle_yaw * 100);
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);

    data_to_send[_cnt++] = BYTE3(_temp2);
    data_to_send[_cnt++] = BYTE2(_temp2);
    data_to_send[_cnt++] = BYTE1(_temp2);
    data_to_send[_cnt++] = BYTE0(_temp2);

    data_to_send[_cnt++] = fly_model;

    data_to_send[_cnt++] = armed;

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }
    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Senser(int16_t a_x, int16_t a_y, int16_t a_z, int16_t g_x, int16_t g_y, int16_t g_z, int16_t m_x,
                        int16_t m_y, int16_t m_z)
{
    uint8_t _cnt = 0;
    volatile int16_t _temp;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x02;
    data_to_send[_cnt++] = 0;

    _temp = a_x;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = a_y;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = a_z;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);

    _temp = g_x;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = g_y;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = g_z;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);

    _temp = m_x;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = m_y;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = m_z;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    /////////////////////////////////////////
    _temp = 0;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }
    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

////////////////////////////////////////////////////////
void ANO_DT_Send_Senser2(int32_t bar_alt, uint16_t csb_alt)
{
    uint8_t _cnt = 0;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x07;
    data_to_send[_cnt++] = 0;

    data_to_send[_cnt++] = BYTE3(bar_alt);
    data_to_send[_cnt++] = BYTE2(bar_alt);
    data_to_send[_cnt++] = BYTE1(bar_alt);
    data_to_send[_cnt++] = BYTE0(bar_alt);

    data_to_send[_cnt++] = BYTE1(csb_alt);
    data_to_send[_cnt++] = BYTE0(csb_alt);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }
    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

///////////////////////////////////////////////////////////////////////////////////
void ANO_DT_Send_RCData(uint16_t thr, uint16_t yaw, uint16_t rol, uint16_t pit, uint16_t aux1, uint16_t aux2,
                        uint16_t aux3, uint16_t aux4, uint16_t aux5, uint16_t aux6)
{
    uint8_t _cnt = 0;
    uint8_t sum = 0;
    uint8_t i;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x03;
    data_to_send[_cnt++] = 0;
    data_to_send[_cnt++] = BYTE1(thr);
    data_to_send[_cnt++] = BYTE0(thr);
    data_to_send[_cnt++] = BYTE1(yaw);
    data_to_send[_cnt++] = BYTE0(yaw);
    data_to_send[_cnt++] = BYTE1(rol);
    data_to_send[_cnt++] = BYTE0(rol);
    data_to_send[_cnt++] = BYTE1(pit);
    data_to_send[_cnt++] = BYTE0(pit);
    data_to_send[_cnt++] = BYTE1(aux1);
    data_to_send[_cnt++] = BYTE0(aux1);
    data_to_send[_cnt++] = BYTE1(aux2);
    data_to_send[_cnt++] = BYTE0(aux2);
    data_to_send[_cnt++] = BYTE1(aux3);
    data_to_send[_cnt++] = BYTE0(aux3);
    data_to_send[_cnt++] = BYTE1(aux4);
    data_to_send[_cnt++] = BYTE0(aux4);
    data_to_send[_cnt++] = BYTE1(aux5);
    data_to_send[_cnt++] = BYTE0(aux5);
    data_to_send[_cnt++] = BYTE1(aux6);
    data_to_send[_cnt++] = BYTE0(aux6);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }

    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_Power(uint16_t votage, uint16_t current, uint8_t flag0, uint8_t flag1, uint16_t flag2, uint16_t flag3)
{
    uint8_t _cnt = 0;
    uint16_t temp;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x05;
    data_to_send[_cnt++] = 0;

    temp = votage;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    temp = current;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    data_to_send[_cnt++] = flag0;
    data_to_send[_cnt++] = flag1;

    temp = flag2;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    temp = flag3;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }

    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_MotoPWM(uint16_t m_1, uint16_t m_2, uint16_t m_3, uint16_t m_4, uint16_t m_5, uint16_t m_6,
                         uint16_t m_7, uint16_t m_8)
{
    uint8_t _cnt = 0;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x06;
    data_to_send[_cnt++] = 0;

    data_to_send[_cnt++] = BYTE1(m_1);
    data_to_send[_cnt++] = BYTE0(m_1);
    data_to_send[_cnt++] = BYTE1(m_2);
    data_to_send[_cnt++] = BYTE0(m_2);
    data_to_send[_cnt++] = BYTE1(m_3);
    data_to_send[_cnt++] = BYTE0(m_3);
    data_to_send[_cnt++] = BYTE1(m_4);
    data_to_send[_cnt++] = BYTE0(m_4);
    data_to_send[_cnt++] = BYTE1(m_5);
    data_to_send[_cnt++] = BYTE0(m_5);
    data_to_send[_cnt++] = BYTE1(m_6);
    data_to_send[_cnt++] = BYTE0(m_6);
    data_to_send[_cnt++] = BYTE1(m_7);
    data_to_send[_cnt++] = BYTE0(m_7);
    data_to_send[_cnt++] = BYTE1(m_8);
    data_to_send[_cnt++] = BYTE0(m_8);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }

    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_speed(uint16_t speed_rol_x, uint16_t speed_pit_y, uint16_t speed_z)
{
    uint8_t _cnt = 0;
    uint16_t temp;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x0B;
    data_to_send[_cnt++] = 0;

    temp = speed_rol_x;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    temp = speed_pit_y;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    temp = speed_z;
    data_to_send[_cnt++] = BYTE1(temp);
    data_to_send[_cnt++] = BYTE0(temp);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }

    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void ANO_DT_Send_PID(uint8_t group, int16_t p1_p, int16_t p1_i, int16_t p1_d, int16_t p2_p, int16_t p2_i, int16_t p2_d,
                     int16_t p3_p, int16_t p3_i, int16_t p3_d)
{
    uint8_t _cnt = 0;
    volatile int16_t _temp;
    uint8_t sum = 0;
    uint8_t i;

    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0xAA;
    data_to_send[_cnt++] = 0x10 + group - 1;
    data_to_send[_cnt++] = 0;

    _temp = p1_p;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p1_i;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p1_d;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p2_p;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p2_i;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p2_d;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p3_p;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p3_i;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);
    _temp = p3_d;
    data_to_send[_cnt++] = BYTE1(_temp);
    data_to_send[_cnt++] = BYTE0(_temp);

    data_to_send[3] = _cnt - 4;

    for(i = 0; i < _cnt; i++)
    {
        sum += data_to_send[i];
    }

    data_to_send[_cnt++] = sum;

    ANO_DT_Send_Data(data_to_send, _cnt);
}

void Flag_Check(void)
{
    test_flag = 0;

    if(!MPU_Err)
    {
        test_flag |= BIT0;
    }
    if(!SPL_Err)
    {
        test_flag |= BIT1;
    }
    if(!NRF_Err)
    {
        test_flag |= BIT2;
    }
    if(ult_ok)
    {
        test_flag |= BIT3;
    }
    if(!Locat_Err)
    {
        test_flag |= BIT4;
    }
    if(LED_warn == 1)
    {
        test_flag |= BIT5; //Low voltage
    }
    if(!Flow_Err)
    {
        test_flag |= BIT6;
    }
}

///******************* (C) COPYRIGHT 2016 ANO TECH *****END OF FILE************/
