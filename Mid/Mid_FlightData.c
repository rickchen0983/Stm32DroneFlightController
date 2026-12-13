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
#include "Mid_IMU.h"

int16_t motor[4];
uint8_t MPU_Err = 1, NRF_Err = 1, SPL_Err = 1;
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

//Read the device ID.
void GetLockCode(void)
{
    ST_CpuID = board_uid_word(); //Low word of the unique device ID
}
