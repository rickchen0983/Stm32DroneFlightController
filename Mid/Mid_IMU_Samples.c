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
#include "Mid_FlightData.h"
#include "Driver_IMU_MPU6050.h"
#include "Driver_LCD_Status.h"
#include "Mid_Definitions.h"
#include "Mid_Filter.h"
#include <string.h>
#include "Driver_LED.h"
#include "Mid_Math.h"
#include "Mid_Kalman.h"
#include "Mid_ANO_DataTransfer.h"

int16_t MpuOffset[6] = {0};

static volatile int16_t *pMpu = (int16_t *)&MPU6050;

int8_t MpuInit(void) //Initialize
{

    bLED_L(); //Front LED on
    aLED_L(); //Front LED on
    fLED_H(); //Rear LED off
    hLED_H(); //Rear LED off

    MPU_Err = 1;
    if(mpu6050_configure() != SUCCESS)
    {
        return FAILED;
    }
    MPU_Err = 0;
    // Request CAL while the IMU is being calibrated.
    lcd_show(LCD_CAL);
    MpuGetOffset();
    if(MPU_Err)
    {
        return FAILED;
    }
    return SUCCESS;
}

/****************************************************************************************
*@brief    
*@brief   
*@param[in]
*****************************************************************************************/

void MpuGetData(void) //Read and filter accelerometer and gyro samples.
{
    uint8_t i;
    uint8_t buffer[12];

    if(mpu6050_read_raw(buffer))
    {
        MPU_Err = 1;
        pwm_stop();
        return;
    }

    for(i = 0; i < 6; i++)
    {
        pMpu[i] = (((int16_t)buffer[i << 1] << 8) | buffer[(i << 1) + 1]) - MpuOffset[i];
        if(i < 3)
        {
            {
                static struct _1_ekf_filter ekf[3] = {
                    {0.02, 0, 0, 0, 0.001, 0.543}, {0.02, 0, 0, 0, 0.001, 0.543}, {0.02, 0, 0, 0, 0.001, 0.543}};
                kalman_1(&ekf[i], (float)pMpu[i]); //Scalar Kalman filter
                pMpu[i] = (int16_t)ekf[i].out;
            }
        }
        if(i > 2)
        {
            uint8_t k = i - 3;
            const float factor = 0.15f; //Filter coefficient
            static float tBuff[3];

            pMpu[i] = tBuff[k] = tBuff[k] * (1 - factor) + pMpu[i] * factor;
        }
    }
}

/****************************************************************************************
*@brief   get mpu offset
*@brief   initial and cmd call this
*@param[in]
*****************************************************************************************/
void MpuGetOffset(void) //Calibrate
{
    int32_t buffer[6] = {0};
    int16_t i;
    uint8_t k = 30;
    const int8_t MAX_GYRO_QUIET = 5;
    const int8_t MIN_GYRO_QUIET = -5;
    /*           wait for calm down    	                                                          */
    int16_t LastGyro[3] = {0};
    int16_t ErrorGyro[3];
    /*           set offset initial to zero    		*/

    memset(MpuOffset, 0, 12);
    MpuOffset[2] = 8192; //set offset from the 8192

    uint32_t start = GetSysTime_us();
    pwm_stop();
    while(k--)
    {
        do
        {
            if(GetSysTime_us() - start > 5000000u)
            {
                MPU_Err = 1;
                return;
            }
            delay_ms(10);
            MpuGetData();
            if(MPU_Err)
            {
                return;
            }
            for(i = 0; i < 3; i++)
            {
                ErrorGyro[i] = pMpu[i + 3] - LastGyro[i];
                LastGyro[i] = pMpu[i + 3];
            }
        } while((ErrorGyro[0] > MAX_GYRO_QUIET) || (ErrorGyro[0] < MIN_GYRO_QUIET) || (ErrorGyro[1] > MAX_GYRO_QUIET) ||
                (ErrorGyro[1] < MIN_GYRO_QUIET) || (ErrorGyro[2] > MAX_GYRO_QUIET) || (ErrorGyro[2] < MIN_GYRO_QUIET));
    }

    /*           throw first 100  group data and make 256 group average as offset                    */
    for(i = 0; i < 356; i++)
    {
        MpuGetData();
        if(MPU_Err)
        {
            return;
        }
        if(100 <= i)
        {
            uint8_t k;
            for(k = 0; k < 6; k++)
            {
                buffer[k] += pMpu[k];
            }
        }
    }

    for(i = 0; i < 6; i++)
    {
        MpuOffset[i] = buffer[i] >> 8;
    }
}

/**************************************END OF FILE*************************************/
