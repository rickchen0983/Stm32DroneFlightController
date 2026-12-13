#pragma once
#include "Driver_NRF24L01.h"

extern uint8_t NRF_SSI, NRF_SSI_CNT; //Radio status
extern uint8_t _CH;                  // Device-derived radio channel
extern uint16_t Nrf_Erro;

void ANO_NRF_Check_Event(void);
uint8_t NRF_Connect(void); //1KHZ
extern void NRF24L01_init(void);
