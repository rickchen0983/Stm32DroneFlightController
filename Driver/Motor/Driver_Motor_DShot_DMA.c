#include "Driver_Board.h"
#include "Driver_Motor_Brushless.h"
#include "Driver_Motor_DShot.h"

#if MOTOR_IS_DSHOT
// STM32L476: TIM1_UP = DMA1 channel 6 request 7, TIM2_UP = channel 2 request 4.
#define TIM1_DMA DMA1_Channel6
#define TIM2_DMA DMA1_Channel2
#define DMA_DONE (DMA_ISR_TCIF6 | DMA_ISR_TCIF2)
#define DMA_ERRORS (DMA_ISR_TEIF6 | DMA_ISR_TEIF2)
#define DMA_FLAGS (DMA_IFCR_CGIF6 | DMA_IFCR_CGIF2)
#define DMA_MODE (DMA_CCR_PL | DMA_CCR_MSIZE_1 | DMA_CCR_PSIZE_1 | DMA_CCR_MINC | DMA_CCR_DIR)

static volatile DshotFrame frame;
static volatile uint8_t active;
static volatile uint8_t sending;

void motor_driver_clock(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
}

void motor_driver_off(void)
{
    TIM1->BDTR = 0;
    GPIOB->BRR = 1u << 3;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (1u << 6);
    TIM2->CCER = 0;
    TIM1->DIER = 0;
    TIM2->DIER = 0;
    TIM1->CR1 = 0;
    TIM2->CR1 = 0;
    TIM1_DMA->CCR = 0;
    TIM2_DMA->CCR = 0;
    DMA1->IFCR = DMA_FLAGS;
    sending = 0;
    active = 0;
}

void motor_driver_init(void)
{
    board_motor_pins();
}

void motor_driver_idle(uint32_t now)
{
    brushless_start(now);
#if ENABLE_MOTORS
    // Reset any partial TIM1 DMA burst left by an asynchronous disarm.
    RCC->APB2RSTR |= RCC_APB2RSTR_TIM1RST;
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_TIM2RST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_TIM1RST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_TIM2RST;
    TIM1->PSC = TIM2->PSC = 0;
    TIM1->ARR = TIM2->ARR = DSHOT_TICKS - 1u;
    // PWM mode 1 with compare preload. PE10 is CH2N alone, PE13/14 are CH3/4.
    TIM1->CCMR1 = TIM2->CCMR1 = TIM_CCMR1_OC2PE | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2M_2;
    TIM1->CCMR2 = TIM_CCMR2_OC3PE | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 |
                  TIM_CCMR2_OC4PE | TIM_CCMR2_OC4M_1 | TIM_CCMR2_OC4M_2;
    // One update requests three consecutive writes starting at CCR2.
    TIM1->DCR = (offsetof(TIM_TypeDef, CCR2) / 4u) | (2u << TIM_DCR_DBL_Pos);
    DMA1_CSELR->CSELR = (DMA1_CSELR->CSELR & ~(DMA_CSELR_C6S | DMA_CSELR_C2S)) |
                         (7u << DMA_CSELR_C6S_Pos) | (4u << DMA_CSELR_C2S_Pos);
    TIM1_DMA->CPAR = (uint32_t)(uintptr_t)&TIM1->DMAR;
    TIM2_DMA->CPAR = (uint32_t)(uintptr_t)&TIM2->CCR2;
    TIM1_DMA->CMAR = (uint32_t)(uintptr_t)&frame.tim1[0][0];
    TIM2_DMA->CMAR = (uint32_t)(uintptr_t)&frame.tim2[0];
#endif
}

#if ENABLE_MOTORS
static void send_frame(void)
{
    // Start with low outputs. The first overflow loads the first bit into
    // preload and the next overflow puts it on the wire for a full bit time.
    TIM1->DIER = TIM2->DIER = 0;
    TIM1->CR1 = TIM2->CR1 = 0;
    TIM1_DMA->CCR = TIM2_DMA->CCR = 0;
    TIM1->CCR2 = TIM1->CCR3 = TIM1->CCR4 = TIM2->CCR2 = 0;
    TIM1->EGR = TIM2->EGR = TIM_EGR_UG;
    TIM1->SR = TIM2->SR = 0;
    DMA1->IFCR = DMA_FLAGS;
    TIM1_DMA->CNDTR = DSHOT_SLOTS * 3u;
    TIM2_DMA->CNDTR = DSHOT_SLOTS;
    __DMB();
    TIM1_DMA->CCR = TIM2_DMA->CCR = DMA_MODE | DMA_CCR_EN;
    TIM1->CCER = TIM_CCER_CC2NE | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM2->CCER = TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_MOE;
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 6)) | (2u << 6);
    TIM1->DIER = TIM2->DIER = TIM_DIER_UDE;
    TIM1->CR1 = TIM_CR1_CEN;
    TIM2->CR1 = TIM_CR1_CEN;
    sending = 1;
}
#endif

uint8_t motor_driver_write(const int16_t command[4], uint16_t throttle, uint32_t now)
{
    if(!brushless_check_hold(throttle, now))
    {
        return 0;
    }
#if ENABLE_MOTORS
    // Both normal-mode transfers must finish well before the next 2 ms tick.
    // Return failure to pwm_guard so it disarms without reusing a busy buffer.
    uint32_t status = DMA1->ISR;
    if(SystemCoreClock != DSHOT_TIMER_HZ || (status & DMA_ERRORS) ||
       (sending && (status & DMA_DONE) != DMA_DONE))
    {
        return 0;
    }
#endif
    active = dshot_encode(&frame, command, throttle);
#if ENABLE_MOTORS
    send_frame();
#endif
    return 1;
}

uint8_t motor_outputs_enabled(void)
{
    return sending && (TIM1->BDTR & TIM_BDTR_MOE) && (TIM2->CCER & TIM_CCER_CC2E);
}

uint8_t motor_command_active(void)
{
    return active;
}
#endif
