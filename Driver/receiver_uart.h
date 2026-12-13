#pragma once
#include <stdint.h>

typedef struct
{
    uint8_t value;
    uint8_t gap;
    uint32_t ms;
} SerialByte;

void receiver_uart_init(void);
uint8_t receiver_uart_end(void);
uint8_t receiver_uart_fault(void);
uint8_t receiver_uart_read(uint8_t end, SerialByte *item);
void receiver_uart_flush(void);
