#pragma once

// Choose one set of startup gains. Independent of motor and receiver type.
#define PID_MODEL_MINI 1
#define PID_MODEL_MAK5 2
#define PID_MODEL_LX7 3

#ifndef PID_MODEL
#define PID_MODEL PID_MODEL_MINI
#endif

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
#else
#error Invalid PID_MODEL. Choose PID_MODEL_MINI, PID_MODEL_MAK5 or PID_MODEL_LX7.
#endif
