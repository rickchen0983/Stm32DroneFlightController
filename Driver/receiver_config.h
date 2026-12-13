#pragma once

// Choose exactly one receiver and rebuild the project.
#define RX_NRF24 1
#define RX_ELRS_CRSF 2
#define RX_FRSKY_SBUS 3
#define RX_FLYSKY_IBUS 4

#ifndef RECEIVER_TYPE
#define RECEIVER_TYPE RX_ELRS_CRSF
#endif

#if RECEIVER_TYPE < RX_NRF24 || RECEIVER_TYPE > RX_FLYSKY_IBUS
#error Invalid RECEIVER_TYPE
#endif

// Set to 0 only for an uninverted SBUS signal.
#define SBUS_INVERTED 1
#define CRSF_BAUD 420000u

// Serial receivers use AETR by default. Indices below are one-based.
#define RX_ROLL_CH 1
#define RX_PITCH_CH 2
#define RX_THROTTLE_CH 3
#define RX_YAW_CH 4
#define RX_ARM_CH 5
