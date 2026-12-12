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
#include "board.h"
#include "LED.h"
#include "ALL_DATA.h"
#include "ALL_DEFINE.h"
//---------------------------------------------------------
/*     you can select the LED statue on enum contains            */
sLED LED = {300, AllFlashLight}; //LED initial statue is off;
uint8_t LED_warn;                //default 300ms flash the status

/**************************************************************
 *  LED Init
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void LEDInit(void)
{
    board_leds();
}

/**************************************************************
 *  LED system
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
/**************************************************************
 *  LED system
 * @param[in] 
 * @param[out] 
 * @return     
 ***************************************************************/
void PilotLED() //flash 300MS interval
{
    static uint32_t LastTime = 0;

    if(SysTick_count - LastTime < LED.FlashTime)
    {

        return;
    }
    else
    {
        LastTime = SysTick_count;
    }
    switch(LED.status)
    {
        case AlwaysOff: //Always off
            bLED_H();
            fLED_H();
            bLED_H();
            hLED_H();
            break;
        case AllFlashLight: //Flash together
            fLED_Toggle();
            bLED_Toggle();
            hLED_Toggle();
            aLED_Toggle();
            break;
        case AlwaysOn: //Always on

            bLED_L();
            fLED_L();
            aLED_L();
            hLED_L();
            break;
        case AlternateFlash: //Alternate LEDs
            bLED_H();
            fLED_L();
            aLED_H();
            hLED_L();
            LED.status = AllFlashLight;
            break;
        case WARNING:
            fLED_Toggle();
            hLED_Toggle();
            bLED_Toggle();
            aLED_Toggle();
            LED.FlashTime = 800;
            break;
        case DANGEROURS:
            bLED_L();
            aLED_L();
            fLED_Toggle();
            hLED_Toggle();
            LED.FlashTime = 70;
            break;
        default:
            LED.status = AlwaysOff;
            break;
    }
}

/**************************END OF FILE*********************************/
