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
#include "ALL_DATA.h"
#include "ALL_DEFINE.h"
#include "control.h"
#include "pid.h"

//------------------------------------------------------------------------------
#undef NULL
#define NULL 0
#undef DISABLE
#define DISABLE 0
#undef ENABLE
#define ENABLE 1
#undef REST
#define REST 0
#undef SET
#define SET 1
#undef EMERGENT
#define EMERGENT 0

#define REMOTE_THR Remote.thr
#define REMOTE_PITCH Remote.pitch
#define REMOTE_ROLL Remote.roll
#define REMOTE_YAW Remote.yaw
//#define measured FeedBack
#define Expect desired

//------------------------------------------------------------------------------
PidObject *(pPidObject[]) = {&pidRateX,
                             &pidRateY,
                             &pidRateZ,
                             &pidRoll,
                             &pidPitch,
                             &pidYaw //Group PID objects so all loops can be reset together when arming.
                             ,
                             &pidHeightRate,
                             &pidHeightHigh,
                             &Flow_SpeedPid_x,
                             &Flow_PosPid_x,
                             &Flow_SpeedPid_y,
                             &Flow_PosPid_y};

/**************************************************************
 * Attitude control
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void FlightPidControl(float dt)
{
    volatile static uint8_t status = WAITING_1;

    switch(status)
    {
        case WAITING_1: //Wait for arming
            if(ALL_flag.unlock)
            {
                status = READY_11;
            }
            break;
        case READY_11:              //Prepare control loops
            pidRest(pPidObject, 8); //Clear PID history from the previous run.

            Angle.yaw = pidYaw.desired = pidYaw.measured = 0; //Capture yaw reference

            status = PROCESS_31;

            break;
        case PROCESS_31: //Start control

            pidRateX.measured = MPU6050.gyroX * Gyro_G; //Inner loop rate in degrees per second
            pidRateY.measured = MPU6050.gyroY * Gyro_G; //Inner loop rate in degrees per second
            pidRateZ.measured = MPU6050.gyroZ * Gyro_G; //Inner loop rate in degrees per second

            pidPitch.measured = Angle.pitch; //Outer loop angle in degrees
            pidRoll.measured = Angle.roll;   //Outer loop angle in degrees
            pidYaw.measured = Angle.yaw;     //Outer loop angle in degrees

            pidUpdate(&pidRoll, dt);        //Run the roll angle controller.
            pidRateX.desired = pidRoll.out; //Use the outer loop output as the inner loop setpoint.
            pidUpdate(&pidRateX, dt);       //Run the inner loop.

            pidUpdate(&pidPitch, dt); //Run the pitch angle controller.
            pidRateY.desired = pidPitch.out;
            pidUpdate(&pidRateY, dt); //Run the inner loop.

            CascadePID(&pidRateZ, &pidYaw, dt); //The cascaded PID helper combines both steps.
            break;
        case EXIT_255:              //Leave control mode
            pidRest(pPidObject, 8); //Reset PID state
            status = WAITING_1;     //Return to disarmed state
            break;
        default:
            status = EXIT_255;
            break;
    }
    if(ALL_flag.unlock == EMERGENT) //Emergency disarm exits PID control.
    {
        status = EXIT_255;
    }
}

int16_t motor[4];
#define MOTOR1 motor[0]
#define MOTOR2 motor[1]
#define MOTOR3 motor[2]
#define MOTOR4 motor[3]

void MotorControl(void) //Motor control
{
    volatile static uint8_t status = WAITING_1;

    if(ALL_flag.unlock == EMERGENT) //Emergency disarm exits PID control.
    {
        status = EXIT_255;
    }
    switch(status)
    {
        case WAITING_1:                            //Wait for arming
            MOTOR1 = MOTOR2 = MOTOR3 = MOTOR4 = 0; //Zero all motor commands when disarmed.
            if(ALL_flag.unlock)
            {
                status = WAITING_2;
            }
        case WAITING_2: //Check for stick input after arming.
            if(Remote.thr > 1100)
            {
                status = PROCESS_31;
            }
            break;
        case PROCESS_31:
        {
            int16_t thr_temp;

            thr_temp = Remote.thr - 1000; //Throttle command

            if(Remote.thr < 1020) //Limit output at low throttle.
            {
                MOTOR1 = MOTOR2 = MOTOR3 = MOTOR4 = 0;
                break;
            }
            MOTOR1 = MOTOR2 = MOTOR3 = MOTOR4 = LIMIT(thr_temp, 0, 900); //Reserve 100 counts for attitude corrections.

            MOTOR1 += +pidRateX.out - pidRateY.out - pidRateZ.out; //Mix attitude corrections into each motor command.
            MOTOR2 += +pidRateX.out + pidRateY.out + pidRateZ.out; //;
            MOTOR3 += -pidRateX.out + pidRateY.out - pidRateZ.out;
            MOTOR4 += -pidRateX.out - pidRateY.out + pidRateZ.out; //;
        }
        break;
        case EXIT_255:
            MOTOR1 = MOTOR2 = MOTOR3 = MOTOR4 = 0; //Zero all motor commands when disarmed.
            status = WAITING_1;
            break;
        default:
            break;
    }

        //	TIM2->CCR1 = LIMIT(MOTOR1,0,1000);  // Update PWM 1
        //	TIM2->CCR2 = LIMIT(MOTOR2,0,1000);  // Update PWM 2
        //	TIM3->CCR1 = LIMIT(MOTOR3,0,1000);  // Update PWM 3
        //	TIM3->CCR2 = LIMIT(MOTOR4,0,1000);  // Update PWM 4
        ////	TIM2->CCR3 = LIMIT(MOTOR3,0,1000);  // Update PWM 3
        ////	TIM2->CCR4 = LIMIT(MOTOR4,0,1000);  // Update PWM 4

#if (FLY_TYPE == 1 || FLY_TYPE == 2)

    PWM0 = LIMIT(MOTOR1, 0, 1000); //Update PWM 1
    PWM1 = LIMIT(MOTOR2, 0, 1000); //Update PWM 2
    PWM2 = LIMIT(MOTOR3, 0, 1000); //Update PWM 3
    PWM3 = LIMIT(MOTOR4, 0, 1000); //Update PWM 4

#elif (FLY_TYPE >= 3)

    PWM0 = 1000 + LIMIT(MOTOR1, 0, 1000); //Update PWM 1
    PWM1 = 1000 + LIMIT(MOTOR2, 0, 1000); //Update PWM 2
    PWM2 = 1000 + LIMIT(MOTOR3, 0, 1000); //Update PWM 3
    PWM3 = 1000 + LIMIT(MOTOR4, 0, 1000); //Update PWM 4

#else
#error Please define FLY_TYPE!

#endif
}

/************************************END OF FILE********************************************/
