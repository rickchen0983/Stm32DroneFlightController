#ifndef _wifi_ufo_h_
#define _wifi_ufo_h_
#include "Driver_Board.h"

extern uint16_t WIFI_UFO_Err;
extern uint8_t WIFI_SSI, WIFI_SSI_CNT;
void WIFI_UFO_Data_Receive_Prepare(uint8_t data);
void WIFI_UFO_Data_Receive_Anl(uint8_t *data_buf, uint8_t num);
uint8_t WIFI_UFO_Connect(void);

#endif
