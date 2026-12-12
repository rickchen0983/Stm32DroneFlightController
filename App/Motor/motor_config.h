#pragma once

// Select the drive interface independently of airframe and receiver.
#define MOTOR_BRUSHED 1
#define MOTOR_BRUSHLESS_PWM 2
#ifndef MOTOR_TYPE
#define MOTOR_TYPE MOTOR_BRUSHLESS_PWM
#endif

// Bench default. This gate applies to both interfaces.
#ifndef ENABLE_MOTORS
#define ENABLE_MOTORS 0
#endif
#if (ENABLE_MOTORS != 0) && (ENABLE_MOTORS != 1)
#error Invalid ENABLE_MOTORS
#endif

#if MOTOR_TYPE != MOTOR_BRUSHED && MOTOR_TYPE != MOTOR_BRUSHLESS_PWM
#error Invalid MOTOR_TYPE
#endif

#define ESC_HOLD_MS 2000u
