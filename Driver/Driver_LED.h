#ifndef __LED_H
#define __LED_H

#include "Driver_Board.h"

#define aLED_H() (GPIOE->BRR = (1u << 8))
#define aLED_L() (GPIOE->BSRR = (1u << 8))
#define aLED_Toggle() (GPIOE->ODR ^= (1u << 8))
#define bLED_H() ((void)0)
#define bLED_L() ((void)0)
#define bLED_Toggle() ((void)0)
#define fLED_H() (GPIOB->BRR = (1u << 2))
#define fLED_L() (GPIOB->BSRR = (1u << 2))
#define fLED_Toggle() (GPIOB->ODR ^= (1u << 2))
#define hLED_H() ((void)0)
#define hLED_L() ((void)0)
#define hLED_Toggle() ((void)0)

typedef struct
{
    uint16_t FlashTime;

    enum
    {
        AlwaysOn,
        AlwaysOff,
        AllFlashLight,
        AlternateFlash,
        WARNING,
        DANGEROURS,
        GET_OFFSET
    } status;
} sLED;

extern sLED LED;
extern void LEDInit(void);
extern void LEDtest(void);
extern void PilotLED(void);
extern uint8_t LED_warn;

#define LED_TAKE_OFF_ENTER LED.status = WARNING
#define LED_TAKE_OFF_EXIT LED.status = AllFlashLight
#define LED_HEIGHT_LOCK_ENTER                                                                                          \
    LED.FlashTime = 50;                                                                                                \
    LED.status = AlternateFlash
#define LED_HEIGHT_LOCK_EXIT                                                                                           \
    LED.FlashTime = 100;                                                                                               \
    LED.status = AllFlashLight
#define LED_3D_ROLL_ENTER LED.status = WARNING
#define LED_3D_ROLL_EXIT LED.status = AllFlashLight
#define LED_SAFTY_TAKE_DOWN_ENTER LED.status = DANGEROURS
#define LED_SAFTY_TAKE_DOWN_EXIT LED.status = AlwaysOn
#define LED_GET_MPU_OFFSET_ENTER LED.status = GET_OFFSET
#define LED_GO_HOME_ENTER LED.status = WARNING
#define LED_GO_HOME_EXIT LED.status = AllFlashLight

#endif
