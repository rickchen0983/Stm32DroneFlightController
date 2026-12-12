#ifndef __ALL_DEFINE_H__
#define __ALL_DEFINE_H__
#include "board.h"
#include "ALL_DATA.h"
#include "INIT.h"
#include "sys.h"
#include "I2C.h"
#include "SPI.h"
#include "nrf24l01.h"
#include "USART3.h"

#include "LED.h"
#include "mpu6050.h"
#include "imu.h"
#include "ANO_DT.h"
#include "Remote.h"
#include "control.h"
#include "myMath.h"
#include "Uart1.h"

#undef SUCCESS
#define SUCCESS 0
#undef FAILED
#define FAILED 1

#define FLY_TYPE 1
#define MOTOR_NUM 4
#define NRF_CSN_GP GPIOH
#define NRF_CE_GP GPIOD
#define NRF24L01_CSN (1u << 1)
#define NRF24L01_CE 1u
#define PWM0 TIM1->CCR2
#define PWM1 TIM1->CCR3
#define PWM2 TIM1->CCR4
#define PWM3 TIM2->CCR2
#endif
