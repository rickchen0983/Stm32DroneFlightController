#pragma once

// Available airframes, receivers and motor interfaces.
#define PID_MODEL_MINI 1
#define PID_MODEL_MAK5 2
#define PID_MODEL_LX7 3

#define RX_NRF24 1
#define RX_ELRS_CRSF 2
#define RX_FRSKY_SBUS 3
#define RX_FLYSKY_IBUS 4

#define MOTOR_BRUSHED 1
#define MOTOR_BRUSHLESS_PWM 2
#define MOTOR_DSHOT300 3
#define MOTOR_DSHOT600 4

// Project defaults. Rebuild after changes. Compiler overrides are supported.
#ifndef PID_MODEL
#define PID_MODEL PID_MODEL_MINI
#endif

#ifndef RECEIVER_TYPE
#define RECEIVER_TYPE RX_ELRS_CRSF
#endif

#ifndef MOTOR_TYPE
#define MOTOR_TYPE MOTOR_BRUSHLESS_PWM
#endif

// Bench default. This gate applies to all motor protocols.
#ifndef ENABLE_MOTORS
#define ENABLE_MOTORS 0
#endif

// Receiver settings
// Set to 0 only for an uninverted SBUS signal.
#define SBUS_INVERTED 1
#define CRSF_BAUD 420000u

// Serial receivers use AETR by default. Indices below are one-based.
#define RX_ROLL_CH 1
#define RX_PITCH_CH 2
#define RX_THROTTLE_CH 3
#define RX_YAW_CH 4
#define RX_ARM_CH 5

// Brushless ESC startup hold
#define ESC_HOLD_MS 2000u

// Legacy identifiers. The mixer is fixed to four motors.
#define FLY_TYPE 1
#define MOTOR_NUM 4

// Validate every selection, including builds that only include the drivers.
#if PID_MODEL != PID_MODEL_MINI && PID_MODEL != PID_MODEL_MAK5 && PID_MODEL != PID_MODEL_LX7
#error Invalid PID_MODEL
#endif

#if RECEIVER_TYPE < RX_NRF24 || RECEIVER_TYPE > RX_FLYSKY_IBUS
#error Invalid RECEIVER_TYPE
#endif

#if (ENABLE_MOTORS != 0) && (ENABLE_MOTORS != 1)
#error Invalid ENABLE_MOTORS
#endif

#if MOTOR_TYPE == MOTOR_DSHOT300 || MOTOR_TYPE == MOTOR_DSHOT600
#define MOTOR_IS_DSHOT 1
#elif MOTOR_TYPE == MOTOR_BRUSHED || MOTOR_TYPE == MOTOR_BRUSHLESS_PWM
#define MOTOR_IS_DSHOT 0
#else
#error Invalid MOTOR_TYPE
#endif

// Only App/INIT.c instantiates the selected gain table.
#ifdef CONFIG_DEFINE_PID_DEFAULTS
typedef struct
{
    float kp;
    float ki;
    float kd;
} PidGains;

typedef struct
{
    PidGains rateRoll;
    PidGains ratePitch;
    PidGains rateYaw;
    PidGains angleRoll;
    PidGains anglePitch;
    PidGains angleYaw;
    PidGains heightRate;
    PidGains heightPosition;
    PidGains flowSpeedX;
    PidGains flowSpeedY;
    PidGains flowPositionX;
    PidGains flowPositionY;
} PidDefaults;

#if PID_MODEL == PID_MODEL_MINI
// Original BlueBird mini quad defaults.
static const PidDefaults pidDefaults =
{
    //                 Kp     Ki     Kd
    .rateRoll       = {1.7f, 0.0f, 0.08f},
    .ratePitch      = {1.7f, 0.0f, 0.08f},
    .rateYaw        = {3.0f, 0.0f, 0.5f},
    .angleRoll      = {7.0f, 0.0f, 0.0f},
    .anglePitch     = {7.0f, 0.0f, 0.0f},
    .angleYaw       = {7.0f, 0.0f, 0.0f},
    .heightRate     = {0.0f, 0.0f, 0.0f},
    .heightPosition = {0.0f, 0.0f, 0.0f},
    .flowSpeedX     = {0.0f, 0.0f, 0.0f},
    .flowSpeedY     = {0.0f, 0.0f, 0.0f},
    .flowPositionX  = {0.0f, 0.0f, 0.0f},
    .flowPositionY  = {0.0f, 0.0f, 0.0f},
};
#elif PID_MODEL == PID_MODEL_MAK5
// Untuned copy of MINI for bench checks only.
static const PidDefaults pidDefaults =
{
    //                 Kp     Ki     Kd
    .rateRoll       = {1.7f, 0.0f, 0.08f},
    .ratePitch      = {1.7f, 0.0f, 0.08f},
    .rateYaw        = {3.0f, 0.0f, 0.5f},
    .angleRoll      = {7.0f, 0.0f, 0.0f},
    .anglePitch     = {7.0f, 0.0f, 0.0f},
    .angleYaw       = {7.0f, 0.0f, 0.0f},
    .heightRate     = {0.0f, 0.0f, 0.0f},
    .heightPosition = {0.0f, 0.0f, 0.0f},
    .flowSpeedX     = {0.0f, 0.0f, 0.0f},
    .flowSpeedY     = {0.0f, 0.0f, 0.0f},
    .flowPositionX  = {0.0f, 0.0f, 0.0f},
    .flowPositionY  = {0.0f, 0.0f, 0.0f},
};
#elif PID_MODEL == PID_MODEL_LX7
// Untuned copy of MINI for static checks only. The printed model is not flight-rated.
static const PidDefaults pidDefaults =
{
    //                 Kp     Ki     Kd
    .rateRoll       = {1.7f, 0.0f, 0.08f},
    .ratePitch      = {1.7f, 0.0f, 0.08f},
    .rateYaw        = {3.0f, 0.0f, 0.5f},
    .angleRoll      = {7.0f, 0.0f, 0.0f},
    .anglePitch     = {7.0f, 0.0f, 0.0f},
    .angleYaw       = {7.0f, 0.0f, 0.0f},
    .heightRate     = {0.0f, 0.0f, 0.0f},
    .heightPosition = {0.0f, 0.0f, 0.0f},
    .flowSpeedX     = {0.0f, 0.0f, 0.0f},
    .flowSpeedY     = {0.0f, 0.0f, 0.0f},
    .flowPositionX  = {0.0f, 0.0f, 0.0f},
    .flowPositionY  = {0.0f, 0.0f, 0.0f},
};
#endif
#endif
