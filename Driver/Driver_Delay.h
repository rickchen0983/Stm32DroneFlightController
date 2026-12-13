#ifndef _DELAY_H
#define _DELAY_H

#include "Driver_Board.h"

#define IRQ_1MS 1000
#define IRQ_2MS 2000
#define IRQ_3MS 3000
#define IRQ_4MS 4000

#define DEFAULT_PERIOD IRQ_1MS

#define ITS_PER_MS 1000 / DEFAULT_PERIOD // Interrupts per millisecond

extern volatile uint32_t TIMIRQCNT;

extern void cycleCounterInit(void);
extern void delay_ms(uint16_t nms);
extern uint32_t GetSysTime_us(void);
extern void delay_us(unsigned int i);
extern float micros(void); //Current system time
void SysTick_IRQ(void);    //Legacy 1 ms tick
#endif
