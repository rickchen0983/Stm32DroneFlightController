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
#include "Mid_PID.h"
#include "Mid_Math.h"

/**************************************************************
 *Reset PID controllers together.
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void pidRest(PidObject **pid, const uint8_t len)
{
    uint8_t i;
    for(i = 0; i < len; i++)
    {
        pid[i]->integ = 0;
        pid[i]->prevError = 0;
        pid[i]->out = 0;
        pid[i]->offset = 0;
    }
}

/**************************************************************
 * Update the PID parameters.
 *
 * @param[in] pid         A pointer to the pid object.
 * @param[in] measured    The measured value
 * @param[in] updateError Set to TRUE if error should be calculated.
 *                        Set to False if pidSetError() has been used.
 * @return PID algorithm output
 ***************************************************************/
void pidUpdate(PidObject *pid, const float dt)
{
    float error;
    float deriv;

    error = pid->desired - pid->measured; //Setpoint minus measurement

    pid->integ += error * dt; //Accumulated error integral

    //  pid->integ = LIMIT(pid->integ,pid->IntegLimitLow,pid->IntegLimitHigh); // Clamp the integral term.

    deriv = (error - pid->prevError) / dt; //Differentiate consecutive errors.

    pid->out = pid->kp * error + pid->ki * pid->integ + pid->kd * deriv; //PID output

    //pid->out = LIMIT(pid->out,pid->OutLimitLow,pid->OutLimitHigh); // Clamp output.

    pid->prevError = error; //Save error for the next update.
}

/**************************************************************
 *  CascadePID
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void CascadePID(PidObject *pidRate, PidObject *pidAngE, const float dt) //Cascaded PID
{
    pidUpdate(pidAngE, dt); //Run the outer loop first.
    pidRate->desired = pidAngE->out;
    pidUpdate(pidRate, dt); //Run the inner loop next.
}

/*******************************END*********************************/
