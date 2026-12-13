//========================================================================
//	Hobby Electronics Studio - https://devotee.taobao.com/
//	STM32 quadcopter QQ group 799870988
//	Author: Xiao Liu
//	Phone: 13728698082
//	Email: 1042763631@qq.com
//	Date: 2020-05-17
//	Version 1.0
//========================================================================
//Kit: https://devotee.taobao.com/
//Kit: https://devotee.taobao.com/
//                 Hobby Electronics Studio
//Original license notice
//
//         For educational use only. Commercial use is prohibited and may result in legal action.
//
//
//
#include "Driver_Board.h"
#include "Driver_Receiver.h"

#if RECEIVER_TYPE != RX_NRF24
static volatile SerialByte queue[256];
static volatile uint8_t put_rc, take_rc, uart_fault;

void USART1_IRQHandler(void)
{
    static uint32_t last_byte;
    uint32_t status = USART1->ISR;
    uint32_t now = SysTick_count;
    uint8_t next = put_rc + 1;
    uint8_t value = (uint8_t)USART1->RDR;
    if((status & 15u) || next == take_rc)
    {
        USART1->ICR = status & 15u;
        uart_fault = 1;
        return;
    }
    if(status & USART_ISR_RXNE)
    {
        queue[put_rc].value = value;
        queue[put_rc].gap = now - last_byte >= 2u;
        queue[put_rc].ms = now;
        last_byte = now;
        put_rc = next;
    }
}

void receiver_uart_init(void)
{
    // PB7 AF7 = USART1_RX. This port receives control frames only.
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(15u << 28)) | (7u << 28);
    GPIOB->MODER = (GPIOB->MODER & ~(3u << 14)) | (2u << 14);
    GPIOB->PUPDR &= ~(3u << 14);
    USART1->CR1 = 0;
    USART1->CR2 = 0;
    USART1->CR3 = 0;
    uint32_t format = 0;
#if RECEIVER_TYPE == RX_FRSKY_SBUS
    const uint32_t baud = 100000u;
    format = USART_CR1_M0 | USART_CR1_PCE; // Eight data bits plus even parity.
    USART1->CR2 = USART_CR2_STOP_1;
#if SBUS_INVERTED
    USART1->CR2 |= USART_CR2_RXINV;
#endif
#elif RECEIVER_TYPE == RX_ELRS_CRSF
    const uint32_t baud = CRSF_BAUD;
#else
    const uint32_t baud = 115200u;
#endif
    GPIOB->PUPDR |= ((USART1->CR2 & USART_CR2_RXINV) ? 2u : 1u) << 14;
    USART1->BRR = (SystemCoreClock + baud / 2u) / baud;
    USART1->CR1 = format | USART_CR1_RE | USART_CR1_RXNEIE | USART_CR1_UE;
    NVIC_SetPriority(USART1_IRQn, 3);
    NVIC_EnableIRQ(USART1_IRQn);
}

uint8_t receiver_uart_end(void)
{
    return put_rc;
}

uint8_t receiver_uart_fault(void)
{
    if(!uart_fault)
    {
        return 0;
    }
    uart_fault = 0;
    receiver_uart_flush();
    return 1;
}

uint8_t receiver_uart_read(uint8_t end, SerialByte *item)
{
    if(take_rc == end)
    {
        return 0;
    }
    *item = queue[take_rc];
    take_rc++;
    return 1;
}

void receiver_uart_flush(void)
{
    take_rc = put_rc;
}
#endif
