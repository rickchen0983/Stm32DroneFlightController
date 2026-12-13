#ifndef __CONTROL_H
#define __CONTROL_H

#include "pid.h"
#include "sys.h"

#include "control_states.h"

extern void FlightPidControl(float FightControlTime);
extern void MotorControl(void);
extern void Mode_Controler(float dt);
#endif
