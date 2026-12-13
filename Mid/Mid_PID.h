/*******************************************************************
 *@title PID control
 *@brief Single and cascaded loops, initialization and state reset
 *@brief Revision history
 *    
 ******************************************************************/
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
#ifndef __PID_H
#define __PID_H
#include "Mid_FlightData.h"
#include <stdbool.h>

extern void CascadePID(PidObject *pidRate, PidObject *pidAngE, const float dt); //Cascaded PID
extern void pidRest(PidObject **pid, const uint8_t len);                        //Reset PID state
extern void pidUpdate(PidObject *pid, const float dt);                          //PID
#endif
