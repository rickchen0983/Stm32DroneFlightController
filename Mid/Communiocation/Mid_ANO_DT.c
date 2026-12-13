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
#include <stdlib.h>
#include <string.h>
#include "Mid_FlightData.h"
#include "Mid_ANO_DT.h"
#include "Driver_USART3.h"
#include "Mid_IMU.h"
#include "Mid_Math.h"
#include "Mid_ANO_DataTransfer.h"
/******************************************************************/
//--------------------------
static void (*restore_defaults)(void);

void ANO_DT_SetRestoreHandler(void (*handler)(void))
{
    restore_defaults = handler;
}

static uint8_t RatePID[18];
static uint8_t AnglePID[18];
static uint8_t HighPID[18];
static uint8_t HighPID4[18];
_flag_st flag;

static struct
{
    uint8_t PID1 : 1;          //Host sent PID group 1
    uint8_t PID2 : 1;          //Host sent PID group 2
    uint8_t PID3 : 1;          //Host sent PID group 3
    uint8_t PID4 : 1;          //Host sent PID group 4
    uint8_t PID5 : 1;          //Host sent PID group 5
    uint8_t PID6 : 1;          //Host sent PID group 6
    uint8_t CMD2_READ_PID : 1; //Host requests PID values
} ANTO_Recived_flag;

/////////////////////////////////////////////////////////////////////////////////////

extern uint16_t save_pid_en;

/***********************************************************************
 * 
 * @param[in] 
 * @param[out] 
 * @return     
 **********************************************************************/
void ANO_Recive(int8_t *pt) //Handle host data
{
    switch(pt[2])
    {
        case ANTO_RATE_PID:
            ANTO_Recived_flag.PID1 = 1;  //PID data received
            memcpy(RatePID, &pt[4], 18); //Save rate gains before the next packet overwrites them.
            break;
        case ANTO_ANGLE_PID: //Angle loop gains
            memcpy(AnglePID, &pt[4], 18);
            ANTO_Recived_flag.PID2 = 1;
            break;
        case ANTO_HEIGHT_PID: //Altitude loop gains
            memcpy(HighPID, &pt[4], 18);
            ANTO_Recived_flag.PID3 = 1;
            break;
        case ANTO_PID4:
            memcpy(HighPID4, &pt[4], 18);
            ANTO_Recived_flag.PID4 = 1;
            break;
        case ANTO_PID5:
            break;
        case ANTO_PID6:
            break;
        case 0x01: //CMD1 calibration requests

            break;
        case 0x02: //CMD2 queries and configuration
        {
            enum //Host request codes
            {
                READ_PID = 0X01,          //Read PID gains
                READ_MODE = 0x02,         //Read flight mode
                READ_ROUTE = 0x21,        //Read waypoints
                READ_VERSION = 0XA0,      //Read firmware version
                RETURN_DEFAULT_PID = 0xA1 //Restore PID defaults
            };

            switch(*(uint8_t *)&pt[4]) //Decode the host command
            {
                case READ_PID: //Host requests PID values
                    ANTO_Recived_flag.CMD2_READ_PID = 1;
                    break;
                case READ_MODE:
                    break;
                case READ_ROUTE:
                    break;
                case READ_VERSION:
                    break;
                case RETURN_DEFAULT_PID:
                    break;
                default:
                    break;
            }
        }
        break;
        case ANTO_RCDATA: //Immediately deal with
            break;
        default:
            break;
    }
    return;
}

/***********************************************************************
 * 
 * @param[in] 
 * @param[out] 
 * @return     
 **********************************************************************/
static void ANTO_Send(const enum ANTO_SEND FUNCTION) //Send data to the host
{
    uint8_t i;
    uint8_t len = 2;
    int16_t Anto[16] = {0};
    int8_t *pt = (int8_t *)(Anto);
    PidObject *pidX = 0;
    PidObject *pidY = 0;
    PidObject *pidZ = 0;
    long _temp;

    switch(FUNCTION)
    {
        case ANTO_RATE_PID: //PID1
            pidX = &pidRateX;
            pidY = &pidRateY;
            pidZ = &pidRateZ;
            goto send_pid;
        case ANTO_ANGLE_PID: //PID2
            pidX = &pidRoll;
            pidY = &pidPitch;
            pidZ = &pidYaw;
            goto send_pid;
        case ANTO_HEIGHT_PID: //PID3
            pidX = &pidHeightRate;
            pidY = &pidHeightHigh;
            pidZ = &Flow_SpeedPid_x;
            goto send_pid;
        case ANTO_PID4: //PID4
            pidX = &Flow_PosPid_x;
            pidY = &Flow_SpeedPid_y;
            pidZ = &Flow_PosPid_y;
            goto send_pid;
        case ANTO_PID5: //PID5
        case ANTO_PID6:
        send_pid:
            if(pidX != NULL)
            {
                Anto[2] = (int16_t)(pidX->kp * 1000);
                Anto[3] = (int16_t)(pidX->ki * 1000);
                Anto[4] = (int16_t)(pidX->kd * 1000);
            }
            if(pidY != NULL)
            {
                Anto[5] = (int16_t)(pidY->kp * 1000);
                Anto[6] = (int16_t)(pidY->ki * 1000);
                Anto[7] = (int16_t)(pidY->kd * 1000);
            }
            if(pidZ != NULL)
            {
                Anto[8] = (int16_t)(pidZ->kp * 1000);
                Anto[9] = (int16_t)(pidZ->ki * 1000);
                Anto[10] = (int16_t)(pidZ->kd * 1000);
            }
            len = 18;
            break;
        case ANTO_MOTOR: //send motor

            len = 8;
            break;
        case ANTO_RCDATA: //Send RC channels
            Anto[2] = Remote.thr;
            Anto[3] = Remote.yaw;
            Anto[4] = Remote.roll;
            Anto[5] = Remote.pitch;
            Anto[6] = Remote.AUX1;
            Anto[7] = Remote.AUX2;
            Anto[8] = Remote.AUX3;
            Anto[9] = Remote.AUX4;
            Anto[10] = Remote.AUX5;
            Anto[11] = Remote.AUX6;
            len = 20;

            break;
        case ANTO_MPU_MAGIC: //Send MPU6050 and magnetometer data
            memcpy(&Anto[2], (int8_t *)&MPU6050, sizeof(_st_Mpu));
            memcpy(&Anto[8], (int8_t *)&AK8975, sizeof(_st_Mag));
            len = 18;
            break;
        case ANTO_SENSER2:
            if(spl_flag == 1) //Barometer present flag
            {
                _temp = (long)FlightData.High.ultra_baro_height; //Barometric altitude
            }
            else
            {
                _temp = 0;
            }
            *(uint16_t *)&Anto[2] = *((uint16_t *)&_temp + 1);
            *(uint16_t *)&Anto[3] = *((uint16_t *)&_temp);
            Anto[4] = (uint32_t)FlightData.High.ultra_height; //Ultrasonic altitude
            //Anto[4] = 0;
            len = 6;

            break;
        case ANTO_STATUS: //send angle

            if(spl_flag == 1) //Barometer present flag
            {
                _temp = ((long)FlightData.High.bara_height); //Barometric altitude
            }
            else
            {
                _temp = 0;
            }

            Anto[2] = (int16_t)(-Angle.roll * 100);
            Anto[3] = (int16_t)(Angle.pitch * 100);
            Anto[4] = (int16_t)(-Angle.yaw * 100);
            *(uint16_t *)&Anto[5] = *((uint16_t *)&_temp + 1);
            *(uint16_t *)&Anto[6] = *((uint16_t *)&_temp); //Low 16 bits of altitude
            switch(Command.FlightMode)
            {
                case LOCK:
                    ALL_flag.slock_flag = 0; //Flight mode in upper byte
                    break;
                case NORMOL:
                    if(ALL_flag.unlock == 1)
                    {

                        ALL_flag.slock_flag = 0x0101;
                    }
                    else
                    {
                        ALL_flag.slock_flag = 0x0100;
                    }
                    break;
                case HEIGHT:
                    if(ALL_flag.unlock == 1)
                    {
                        ALL_flag.slock_flag = 0x0201;
                    }
                    else
                    {
                        ALL_flag.slock_flag = 0x0200;
                    }
                    break;
                case Flow_POSITION:
                    if(ALL_flag.unlock == 1)
                    {
                        ALL_flag.slock_flag = 0x0301;
                    }
                    else
                    {
                        ALL_flag.slock_flag = 0x0300;
                    }
                    break;
                default:
                    ALL_flag.slock_flag = 0;
                    break;
            }
            Anto[7] = ALL_flag.slock_flag;
            len = 12;
            break;
        case ANTO_POWER:

            break;
        default:
            break;
    }

    Anto[0] = 0XAAAA;
    Anto[1] = len | FUNCTION << 8;
    pt[len + 4] = (int8_t)(0xAA + 0xAA);
    for(i = 2; i < len + 4; i += 2) //a swap with b;
    {
        pt[i] ^= pt[i + 1];
        pt[i + 1] ^= pt[i];
        pt[i] ^= pt[i + 1];
        pt[len + 4] += pt[i] + pt[i + 1];
    }

    USART3_SendByte(pt, len + 5);
}

/***********************************************************************
 * polling  work.
 * @param[in] 
 * @param[out] 
 * @return     
 **********************************************************************/
void ANTO_polling(void) //Poll the host interface
{
    volatile static uint8_t status = 0;
    switch(status)
    {
        case 0:

            status = 1;
            break;
        case 1:

            if(*(uint8_t *)&ANTO_Recived_flag != 0) //Pause telemetry while handling host requests.
            {
                status = 2;
            }
            else
            {
                ANTO_Send(ANTO_MPU_MAGIC);
                //			delay_ms(1);
                ANTO_Send(ANTO_STATUS);
                //			delay_ms(1);
                ANTO_Send(ANTO_RCDATA);
                //			delay_ms(1);
                ANTO_Send(ANTO_SENSER2);
                //			delay_ms(1);
            }
            break;
        case 2:
            if(*(uint8_t *)&ANTO_Recived_flag == 0) //Resume telemetry when all requests have been handled.
            {
                status = 1;
            }

            if(ANTO_Recived_flag.CMD2_READ_PID) //Check for a PID read request.
            {
                ANTO_Send(ANTO_RATE_PID);
                delay_ms(1);
                ANTO_Send(ANTO_ANGLE_PID);
                delay_ms(1);
                ANTO_Send(ANTO_HEIGHT_PID);
                delay_ms(1);
                ANTO_Send(ANTO_PID4);
                delay_ms(1);
                ANTO_Recived_flag.CMD2_READ_PID = 0;
            }

            if(*(uint8_t *)&ANTO_Recived_flag & 0x3f) //PID data received
            {
                PidObject *pidX = 0;
                PidObject *pidY = 0;
                PidObject *pidZ = 0;
                uint8_t *P;

                if(ANTO_Recived_flag.PID1)
                {
                    pidX = &pidRateX;
                    pidY = &pidRateY;
                    pidZ = &pidRateZ;
                    P = RatePID;
                    ANTO_Recived_flag.PID1 = 0;
                }
                else if(ANTO_Recived_flag.PID2)
                {
                    pidX = &pidRoll;
                    pidY = &pidPitch;
                    pidZ = &pidYaw;
                    P = AnglePID;
                    ANTO_Recived_flag.PID2 = 0;
                }
                else if(ANTO_Recived_flag.PID3)
                {
                    pidX = &pidHeightRate;
                    pidY = &pidHeightHigh;
                    pidZ = &Flow_SpeedPid_x;
                    P = HighPID;
                    ANTO_Recived_flag.PID3 = 0;
                }
                else if(ANTO_Recived_flag.PID4)
                {
                    pidX = &Flow_PosPid_x;
                    pidY = &Flow_SpeedPid_y;
                    pidZ = &Flow_PosPid_y;
                    P = HighPID4;
                    ANTO_Recived_flag.PID4 = 0;
                }
                else
                {
                    break;
                }
                {
                    union
                    {
                        uint16_t _16;
                        uint8_t _u8[2];
                    } data;

                    if(pidX != NULL)
                    {
                        data._u8[1] = P[0];
                        data._u8[0] = P[1];
                        pidX->kp = data._16 / 1000.0f;
                        data._u8[1] = P[2];
                        data._u8[0] = P[3];
                        pidX->ki = data._16 / 1000.0f;
                        data._u8[1] = P[4];
                        data._u8[0] = P[5];
                        pidX->kd = data._16 / 1000.0f;
                    }
                    if(pidY != NULL)
                    {
                        data._u8[1] = P[6];
                        data._u8[0] = P[7];
                        pidY->kp = data._16 / 1000.0f;
                        data._u8[1] = P[8];
                        data._u8[0] = P[9];
                        pidY->ki = data._16 / 1000.0f;
                        data._u8[1] = P[10];
                        data._u8[0] = P[11];
                        pidY->kd = data._16 / 1000.0f;
                    }
                    if(pidZ != NULL)
                    {
                        data._u8[1] = P[12];
                        data._u8[0] = P[13];
                        pidZ->kp = data._16 / 1000.0f;
                        data._u8[1] = P[14];
                        data._u8[0] = P[15];
                        pidZ->ki = data._16 / 1000.0f;
                        data._u8[1] = P[16];
                        data._u8[0] = P[17];
                        pidZ->kd = data._16 / 1000.0f;
                    }
                }
            }
            break;
        default:
            break;
    }
}

////////////////////////////////////////////////////////////////////////
////////////////////////Legacy USART3 receive handler///////////////////////////////
////////////////////////////////////////////////////////////////////////
static int8_t CheckSend[7] = {0xAA, 0XAA, 0xEF, 2, 0, 0, 0};
uint8_t TxBuffer3[256];
uint8_t TxCounter3 = 0;
uint8_t count3 = 0;

//////////////////Return checksum to host////////////////////////////////////////////////////
static void ANO_DT_Send_Check(uint8_t head, uint8_t check_sum)
{
    uint8_t sum = 0, i = 0;
    data_to_send[0] = CheckSend[0] = 0xAA;
    data_to_send[1] = CheckSend[1] = 0xAA;
    data_to_send[2] = CheckSend[2] = 0xEF;
    data_to_send[3] = CheckSend[3] = 2;
    data_to_send[4] = CheckSend[4] = head;
    data_to_send[5] = CheckSend[5] = check_sum;
    for(i = 0; i < 6; i++)
    {
        sum += CheckSend[i];
    }
    data_to_send[6] = CheckSend[6] = sum;

    Send_Check = 1; //Flags from the radio controller

    USART3_SendByte(CheckSend, 7); //Send over UART
}

/////////////////////////////////////////////////////////////////////////////////////
//Assemble a frame one byte at a time.
//Feed each incoming byte into this parser.
//Dispatch complete frames to the decoder.
void ANO_DT_Data_Receive_Prepare(uint8_t data)
{
    static uint8_t RxBuffer[50];
    static uint8_t _data_len = 0, _data_cnt = 0;
    static uint8_t state = 0;

    if(state == 0 && data == 0xAA) //Frame header
    {
        state = 1;
        RxBuffer[0] = data;
    }
    else if(state == 1 && data == 0xAF) //Frame header
    {
        state = 2;
        RxBuffer[1] = data;
    }
    else if(state == 2 && data < 0XF1) //Function code
    {
        state = 3;
        RxBuffer[2] = data;
    }
    else if(state == 3 && data > 0 && data <= 45) //Length
    {
        state = 4;
        RxBuffer[3] = data;
        _data_len = data; //Save payload length
        _data_cnt = 0;
    }
    else if(state == 4 && _data_len > 0) //Read payload bytes
    {
        _data_len--;
        RxBuffer[4 + _data_cnt++] = data;
        if(_data_len == 0)
        {
            state = 5;
        }
    }
    else if(state == 5)
    {
        state = 0;
        RxBuffer[4 + _data_cnt] = data;
#if RECEIVER_TYPE != RX_NRF24
        // Keep USB telemetry and tuning, but do not mix a second RC source.
        if(RxBuffer[2] == 0x03)
        {
            return;
        }
#endif
        ANO_DT_Data_Receive_Anl(RxBuffer, _data_cnt + 5); //Decode the frame
    }
    else
    {
        state = 0;
    }
}

/////////////////////////////////////////////////////////////////////////////////////
//Validate the complete frame before decoding it.
//Process the command after validation.
//Called by Data_Receive_Prepare
void ANO_DT_Data_Receive_Anl(uint8_t *data_buf, uint8_t num)
{
    if(num < 6 || num != data_buf[3] + 5)
    {
        return;
    }
    if(data_buf[2] == 3 && data_buf[3] != 20)
    {
        return;
    }
    if(data_buf[2] >= 0x10 && data_buf[3] < 18)
    {
        return;
    }

    uint8_t sum = 0, i = 0;
    for(i = 0; i < (num - 1); i++)
    {
        sum += *(data_buf + i);
    }
    if(!(sum == *(data_buf + num - 1)))
    {
        return; //Verify checksum
    }
    if(!(*(data_buf) == 0xAA && *(data_buf + 1) == 0xAF))
    {
        return; //Verify frame header
    }

    if(*(data_buf + 2) == 0X01) //Calibration requests
    {
        if(*(data_buf + 4) == 0X01)
            ; //mpu6050.Acc_CALIBRATE = 1;
        if(*(data_buf + 4) == 0X02)
            ; //mpu6050.Gyro_CALIBRATE = 1;
        if(*(data_buf + 4) == 0X03)
        {
            ; //mpu6050.Acc_CALIBRATE = 1;
            ; //mpu6050.Gyro_CALIBRATE = 1;
        }
    }

    else if(*(data_buf + 2) == 0X02) //Read controller information
    {

        if(*(data_buf + 4) == 0X01)
        {
            ANTO_Recived_flag.CMD2_READ_PID = 1; //Read PID values
            f.send_pid = 1;
            cnt = 0;
        }
        if(*(data_buf + 4) == 0X02)
        {
        }
        if(*(data_buf + 4) == 0XA0) //Read firmware version
        {
            f.send_version = 1;
        }
        if(*(data_buf + 4) == 0XA1) //Restore defaults
        {
            //           Sort_PID_Flag=2;
            if(restore_defaults)
            {
                restore_defaults();
            }
        }
    }
    else if(*(data_buf + 2) == 0X03) //Decode RC channels
    {

        flag.NS = 1; //Input source 1 = radio, 2 = Wi-Fi, 3 = Bluetooth
        Remote.thr = (volatile int16_t)(*(data_buf + 4) << 8) | *(data_buf + 5);
        Remote.thr = LIMIT(Remote.thr, 1000, 2000);
        Remote.yaw = (volatile int16_t)(*(data_buf + 6) << 8) | *(data_buf + 7);
        Remote.yaw = LIMIT(Remote.yaw, 1000, 2000);
        Remote.roll = (volatile int16_t)(*(data_buf + 8) << 8) | *(data_buf + 9);
        Remote.roll = LIMIT(Remote.roll, 1000, 2000);
        Remote.pitch = (volatile int16_t)(*(data_buf + 10) << 8) | *(data_buf + 11);
        Remote.pitch = LIMIT(Remote.pitch, 1000, 2000);
        Remote.AUX1 = (volatile int16_t)(*(data_buf + 12) << 8) | *(data_buf + 13);
        Remote.AUX1 = LIMIT(Remote.AUX1, 1000, 2000);
        Remote.AUX2 = (volatile int16_t)(*(data_buf + 14) << 8) | *(data_buf + 15);
        Remote.AUX2 = LIMIT(Remote.AUX2, 1000, 2000);
        Remote.AUX3 = (volatile int16_t)(*(data_buf + 16) << 8) | *(data_buf + 17);
        Remote.AUX3 = LIMIT(Remote.AUX3, 1000, 2000);
        Remote.AUX4 = (volatile int16_t)(*(data_buf + 18) << 8) | *(data_buf + 19);
        Remote.AUX4 = LIMIT(Remote.AUX4, 1000, 2000);
        Remote.AUX5 = (volatile int16_t)(*(data_buf + 20) << 8) | *(data_buf + 21);
        Remote.AUX5 = LIMIT(Remote.AUX5, 1000, 2000);
        Remote.AUX6 = (volatile int16_t)(*(data_buf + 22) << 8) | *(data_buf + 23);
        Remote.AUX6 = LIMIT(Remote.AUX6, 1000, 2000);
        //			key_function(RX_CH[AUX4]);
    }
    else if(*(data_buf + 2) == 0X10) //PID1
    {
        memcpy(RatePID, &data_buf[4], 18);       //Save rate gains before the next packet overwrites them.
        ANTO_Recived_flag.PID1 = 1;              //Mark PID data pending
        ANO_DT_Send_Check(*(data_buf + 2), sum); //Send checksum
    }
    else if(*(data_buf + 2) == 0X11) //PID2
    {
        memcpy(AnglePID, &data_buf[4], 18);      //Save rate gains before the next packet overwrites them.
        ANTO_Recived_flag.PID2 = 1;              //Mark PID data pending
        ANO_DT_Send_Check(*(data_buf + 2), sum); //Send checksum
    }
    else if(*(data_buf + 2) == 0X12) //PID3
    {
        memcpy(HighPID, &data_buf[4], 18);       //Save rate gains before the next packet overwrites them.
        ANTO_Recived_flag.PID3 = 1;              //Mark PID data pending
        ANO_DT_Send_Check(*(data_buf + 2), sum); //Send checksum
    }
    else if(*(data_buf + 2) == 0X13) //PID4
    {

        memcpy(HighPID4, &data_buf[4], 18); //Save rate gains before the next packet overwrites them.
        ANTO_Recived_flag.PID4 = 1;         //Mark PID data pending
        ANO_DT_Send_Check(*(data_buf + 2), sum);
    }
    else if(*(data_buf + 2) == 0X14) //PID5
    {
        ANO_DT_Send_Check(*(data_buf + 2), sum);
    }
    else if(*(data_buf + 2) == 0X15) //PID6
    {
        ANO_DT_Send_Check(*(data_buf + 2), sum);
        //        Sort_PID_Cnt++;
        //        Sort_PID_Flag=1;
    }
    else if(*(data_buf + 2) == 0XF1)
    {

        //			set_flag = ( (volatile int16_t)(*(data_buf+4)<<8)|*(data_buf+5) );
        //
        ////			if((set_flag&BIT0) && SPL_Err==0)	keep_high_mode=1;	else keep_high_mode=0;
        ////			if(set_flag&BIT1)	Throw_Fly_Mode=1; else Throw_Fly_Mode=0;
        ////			if(set_flag&BIT2)	No_Head_Mode=1; else No_Head_Mode=0;
        ////			if(set_flag&BIT3)	turn_head=-1; else turn_head=1;
        ////
        ////			if(set_flag&BIT4 && Locat_Err==0 || set_flag&BIT5 && Flow_Err==0)
        ////						Fixed_Point_Mode=1;
        ////			else	Fixed_Point_Mode=0;
        ////			LED_warn = 2;
    }
    else
    {
        ;
    }
}

/************************END OF FILE********************/
