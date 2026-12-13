#ifndef _REMOTE_H
#define _REMOTE_H
#include "Driver_Board.h"

extern uint16_t test_flag, set_flag;
extern void RC_Analy(void);
#if RECEIVER_TYPE == RX_NRF24
extern void Rc_Connect(void);
#else
void serial_receiver_init(void);
void serial_receiver_reset(void);
void serial_receiver_poll(void);
#endif
#endif
