#include "ALL_DEFINE.h"
#include "lcd_status.h"
#include "scheduler.h"

// MB1184. Clock tree: HSI16 / 2 * 18 / 2, both APBs at 72 MHz.
static void clock_init(void)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_PWREN;
    (void)RCC->APB1ENR1;
    PWR->CR1 = (PWR->CR1 & ~PWR_CR1_VOS) | PWR_CR1_VOS_0;
    while(PWR->SR2 & PWR_SR2_VOSF)
    {
    }
    FLASH->ACR = FLASH_ACR_LATENCY_4WS | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
    while((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_4WS)
    {
    }
    RCC->CR |= RCC_CR_HSION;
    while(!(RCC->CR & RCC_CR_HSIRDY))
    {
    }
    RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | RCC_PLLCFGR_PLLM_0 | (18u << RCC_PLLCFGR_PLLN_Pos) | RCC_PLLCFGR_PLLREN;
    RCC->CR |= RCC_CR_PLLON;
    while(!(RCC->CR & RCC_CR_PLLRDY))
    {
    }
    RCC->CFGR = RCC_CFGR_SW_PLL;
    while((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL)
    {
    }
    SystemCoreClockUpdate();
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIODEN | RCC_AHB2ENR_GPIOEEN | RCC_AHB2ENR_GPIOHEN;
    (void)RCC->AHB2ENR;
    SysTick_Config(SystemCoreClock / 1000u);
    NVIC_SetPriority(SysTick_IRQn, 1);
}

static void pin(GPIO_TypeDef *port, unsigned n, unsigned mode, unsigned af)
{
    unsigned shift = 2 * n, a = 4 * (n % 8);
    port->AFR[n / 8] = (port->AFR[n / 8] & ~(15u << a)) | (af << a);
    port->OSPEEDR |= 2u << shift;
    port->PUPDR &= ~(3u << shift);
    port->MODER = (port->MODER & ~(3u << shift)) | (mode << shift);
}

void board_leds(void)
{
    pin(GPIOB, 2, 1, 0);
    pin(GPIOE, 8, 1, 0);
}

static volatile uint32_t last_rc, last_loop;
static volatile int running, valid_rc;

void pwm_stop(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM2->CCER = 0;
    PWM0 = PWM1 = PWM2 = PWM3 = 0;
#if RECEIVER_TYPE != RX_NRF24
    serial_receiver_reset();
#endif
    valid_rc = 0;
    ALL_flag.unlock = 0;
}

void pwm_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    RCC->APB1ENR1 |= RCC_APB1ENR1_TIM2EN;
    (void)RCC->APB1ENR1;
    pwm_stop();
    TIM1->PSC = TIM2->PSC = 3;
    TIM1->ARR = TIM2->ARR = 999;
    TIM1->CCMR1 = TIM2->CCMR1 = 0x6800; // CH2 PWM1, preload
    TIM1->CCMR2 = 0x6868;
    TIM1->CCER = TIM_CCER_CC2E | TIM_CCER_CC3E | TIM_CCER_CC4E;
    TIM1->EGR = TIM2->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM2->CR1 = TIM_CR1_CEN;
    pin(GPIOE, 11, 2, 1);
    pin(GPIOE, 13, 2, 1);
    pin(GPIOE, 14, 2, 1);
    pin(GPIOB, 3, 2, 1);
    GPIOB->PUPDR |= 2u << 6;
    GPIOE->PUPDR |= (2u << 22) | (2u << 26) | (2u << 28);
}

void radio_received(void)
{
    radio_received_at(SysTick_count);
}

uint8_t radio_link_valid(void)
{
    return valid_rc && SysTick_count - last_rc <= 100u;
}

void radio_received_at(uint32_t ms)
{
    last_rc = ms;
    valid_rc = 1;
}

void pwm_guard(void)
{
    last_loop = SysTick_count;
    if(MPU_Err || NRF_Err || !valid_rc || last_loop - last_rc > 100)
    {
        pwm_stop();
        return;
    }
    if(ALL_flag.unlock != 1)
    {
        TIM1->BDTR = 0;
        TIM2->CCER = 0;
        PWM0 = PWM1 = PWM2 = PWM3 = 0;
        return;
    }
#if ENABLE_MOTORS
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM2->CCER = TIM_CCER_CC2E;
#endif
}

void SysTick_Handler(void)
{
    SysTick_count++;
    if(!running)
    {
        return;
    }
    if(SysTick_count - last_loop > 10 || SysTick_count - last_rc > 100)
    {
        pwm_stop();
    }
    if(!(SysTick_count & 1))
    {
        Loop_check();
    }
}

uint32_t GetSysTime_us(void)
{
    uint32_t ms, v;
    do
    {
        ms = SysTick_count;
        v = SysTick->VAL;
    } while(ms != SysTick_count);
    return ms * 1000 + (SysTick->LOAD - v) / 72;
}

void delay_us(unsigned n)
{
    uint32_t t = GetSysTime_us();
    while(GetSysTime_us() - t < n)
    {
    }
}

void delay_ms(uint16_t n)
{
    delay_us(1000u * n);
}

float micros(void)
{
    return GetSysTime_us() * 0.001f;
}

// Open-drain software I2C on the extension bus. 3.3 V external pull-ups.
#if RECEIVER_TYPE == RX_NRF24
#define IIC_PORT GPIOB
#define IIC_SCL_PIN 6
#define IIC_SDA_PIN 7
#else
#define IIC_PORT GPIOE
#define IIC_SCL_PIN 10
#define IIC_SDA_PIN 12
#endif
#define SCL (1u << IIC_SCL_PIN)
#define SDA (1u << IIC_SDA_PIN)

static void line(unsigned mask, int high)
{
    IIC_PORT->BSRR = high ? mask : mask << 16;
    delay_us(2);
}

void IIC_Init(void)
{
    IIC_PORT->BSRR = SCL | SDA;
    IIC_PORT->OTYPER |= SCL | SDA;
    pin(IIC_PORT, IIC_SCL_PIN, 1, 0);
    pin(IIC_PORT, IIC_SDA_PIN, 1, 0);
}

static void start(void)
{
    line(SDA, 1);
    line(SCL, 1);
    line(SDA, 0);
    line(SCL, 0);
}

static void stop(void)
{
    line(SDA, 0);
    line(SCL, 1);
    line(SDA, 1);
}

static int bit_io(int x)
{
    line(SDA, x);
    line(SCL, 1);
    int v = !!(IIC_PORT->IDR & SDA);
    line(SCL, 0);
    return v;
}

static int send_byte(uint8_t v)
{
    for(int b = 7; b >= 0; b--)
    {
        bit_io(v & (1 << b));
    }
    return bit_io(1);
}

int8_t IIC_Write_One_Byte(uint8_t a, uint8_t r, uint8_t v)
{
    start();
    int err = send_byte(a) || send_byte(r) || send_byte(v);
    stop();
    return err;
}

int8_t IIC_read_Bytes(uint8_t a, uint8_t r, uint8_t *buf, uint8_t n)
{
    start();
    if(send_byte(a) || send_byte(r))
    {
        stop();
        return 1;
    }
    start();
    if(send_byte(a | 1))
    {
        stop();
        return 1;
    }
    while(n--)
    {
        uint8_t v = 0;
        for(int i = 0; i < 8; i++)
        {
            v = (v << 1) | bit_io(1);
        }
        bit_io(!n);
        *buf++ = v;
    }
    stop();
    return 0;
}

int8_t IIC_Read_One_Byte(uint8_t a, uint8_t r)
{
    uint8_t v;
    return IIC_read_Bytes(a, r, &v, 1) ? -1 : (int8_t)v;
}

// SPI mode 0, GPIO implementation to avoid LCD and timer pin conflicts.
void SPI_Config(void)
{
    GPIOH->BSRR = 2;
    GPIOD->BRR = 1;
    GPIOE->BRR = (1u << 10) | (1u << 15);
    pin(GPIOH, 1, 1, 0);
    pin(GPIOD, 0, 1, 0);
    pin(GPIOE, 10, 1, 0);
    pin(GPIOE, 12, 0, 0);
    pin(GPIOE, 15, 1, 0);
    GPIOE->PUPDR |= 2u << 24;
    delay_ms(5);
}

uint8_t SPI_RW(uint8_t x)
{
    uint8_t v = 0;
    for(int i = 7; i >= 0; i--)
    {
        GPIOE->BSRR = (x & (1 << i)) ? (1u << 15) : (1u << 31);
        __NOP();
        __NOP();
        __NOP();
        GPIOE->BSRR = 1u << 10;
        __NOP();
        __NOP();
        __NOP();
        v = (v << 1) | ((GPIOE->IDR >> 12) & 1);
        GPIOE->BRR = 1u << 10;
    }
    return v;
}

// The original USART3 protocol is routed to the ST-LINK VCP.
static volatile uint8_t rx[256], head, tail, tx[256], put, take;
float voltage; // No flight battery divider on MB1184.

void USART3_Config(uint32_t baud)
{
    RCC->APB1ENR1 |= RCC_APB1ENR1_USART2EN;
    (void)RCC->APB1ENR1;
    pin(GPIOD, 5, 2, 7);
    pin(GPIOD, 6, 2, 7);
    GPIOD->PUPDR |= 1u << 12;
    USART2->BRR = SystemCoreClock / baud;
    USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART2_IRQn, 4);
    NVIC_EnableIRQ(USART2_IRQn);
}

void USART2_IRQHandler(void)
{
    uint32_t status = USART2->ISR;
    if(status & USART_ISR_RXNE)
    {
        uint8_t v = USART2->RDR, next = head + 1;
        if(next != tail && !(status & 15))
        {
            rx[head] = v;
            head = next;
        }
    }
    USART2->ICR = status & 15;
    if((status & USART_ISR_TXE) && (USART2->CR1 & USART_CR1_TXEIE))
    {
        if(put != take)
        {
            USART2->TDR = tx[take++];
        }
        if(put == take)
        {
            USART2->CR1 &= ~USART_CR1_TXEIE;
        }
    }
}

void USART3_Send1(const int8_t v)
{
    uint8_t next = put + 1;
    while(next == take)
    {
    }
    tx[put] = v;
    put = next;
    USART2->CR1 |= USART_CR1_TXEIE;
}

void USART3_SendByte(const int8_t *data, uint8_t n)
{
    while(n--)
    {
        USART3_Send1(*data++);
    }
}

static void report(const char *s)
{
    while(*s)
    {
        USART3_Send1(*s++);
    }
}

int main(void)
{
    clock_init();
    ALL_Init();
    if(MPU_Err || NRF_Err)
    {
        pwm_stop();
        for(;;)
        {
            GPIOB->BSRR = 4;
            lcd_fault(MPU_Err, NRF_Err);
            GPIOE->ODR ^= 256;
            report(MPU_Err ? "MPU6050 FAIL  " : "MPU6050 OK  ");
#if RECEIVER_TYPE == RX_NRF24
            report(NRF_Err ? "NRF24 FAIL\r\n" : "NRF24 OK\r\n");
#else
            report("Serial receiver mode\r\n");
#endif
            delay_ms(500);
        }
    }
    tail = head;
    last_loop = SysTick_count;
    uint32_t last_display = SysTick_count - 50u;
    running = 1;
    for(;;)
    {
        main_loop();
        if(SysTick_count - last_display >= 50u)
        {
            last_display = SysTick_count;
            uint8_t enabled = (TIM1->BDTR & TIM_BDTR_MOE) && (TIM2->CCER & TIM_CCER_CC2E);
            uint8_t command = PWM0 || PWM1 || PWM2 || PWM3;
            lcd_update(valid_rc, ALL_flag.unlock == 1, enabled, command);
        }
        if(head != tail)
        {
            uint8_t v = rx[tail++];
            ANO_DT_Data_Receive_Prepare(v);
        }
        if(MPU_Err || NRF_Err)
        {
            pwm_stop();
            GPIOB->BSRR = 4;
            for(;;)
            {
                lcd_fault(MPU_Err, NRF_Err);
                report("Runtime sensor or radio fault. Reset required.\r\n");
                delay_ms(500);
            }
        }
    }
}

// ST startup calls newlib constructors. No hosted CRT startup is linked.
void _init(void)
{
}
