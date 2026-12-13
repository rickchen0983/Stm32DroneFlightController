#ifndef __CONTROL_H
#define __CONTROL_H

#include "Mid_PID.h"
#include "Mid_System.h"

#include "Mid_ControlStates.h"

extern void FlightPidControl(float FightControlTime);
extern void MotorControl(void);
extern void Mode_Controler(float dt);
#endif
