/***************************************************************/
#include "board.h"
/***************************************************************/
#ifndef __NRF24L01_H
#define __NRF24L01_H
/***************************************************************/

//Radio address and payload widths
#define TX_ADR_WIDTH 5    //Five-byte address
#define RX_ADR_WIDTH 5    //Five-byte address
#define TX_PLOAD_WIDTH 32 //Payload buffer size in bytes
#define RX_PLOAD_WIDTH 32 //Payload buffer size in bytes

/****************************************************************************************************/
//nRF24L01 commands
#define SPI_READ_REG 0x00  //Read register, address in bits 4:0
#define SPI_WRITE_REG 0x20 //Write register, address in bits 4:0
#define R_RX_PL_WID 0x60
#define RD_RX_PLOAD 0x61 //Read 1 to 32 payload bytes
#define WR_TX_PLOAD 0xA0 //Write 1 to 32 payload bytes
#define FLUSH_TX 0xE1    //Flush TX FIFO in transmit mode
#define FLUSH_RX 0xE2    //Flush RX FIFO in receive mode
#define REUSE_TX_PL 0xE3 //Reuse the last payload while CE stays high.
#define NOP 0xFF         //Read status without changing registers.
//SPI register addresses
// CONFIG bits 0 through 3 select direction, power, CRC width and CRC enable.
// Interrupt mask bits 4 through 6 control MAX_RT, TX_DS and RX_DR.
#define NCONFIG 0x00
#define EN_AA 0x01      //Enable automatic acknowledgement for pipes 0 through 5.
#define EN_RXADDR 0x02  //Enable RX pipes 0 through 5.
#define SETUP_AW 0x03   //Address width codes 1, 2 and 3 select 3, 4 and 5 bytes.
#define SETUP_RETR 0x04 //Retry count in bits 3:0 and delay code in bits 7:4.
#define RF_CH 0x05      //RF channel in bits 6:0
#define RF_SETUP 0x06   //Data rate, TX power and LNA gain
// STATUS bit 0 is TX full, bits 3:1 identify the RX pipe, bit 4 indicates the retry limit.
// Bits 5 and 6 indicate TX completion and RX data.
#define STATUS 0x07
#define MAX_TX 0x10 //Retry limit interrupt
#define TX_OK 0x20  //Transmit complete interrupt
#define RX_OK 0x40  //Receive interrupt

#define OBSERVE_TX 0x08 //Lost packet count in bits 7:4 and retry count in bits 3:0.
#define CD 0x09         //Carrier detect in bit 0
#define RX_ADDR_P0 0x0A //Pipe 0 RX address, up to five bytes, least significant byte first.
#define RX_ADDR_P1 0x0B //Pipe 1 RX address, up to five bytes, least significant byte first.
#define RX_ADDR_P2 0x0C //Pipe 2 RX address, upper bytes shared with pipe 1.
#define RX_ADDR_P3 0x0D //Pipe 3 RX address, upper bytes shared with pipe 1.
#define RX_ADDR_P4 0x0E //Pipe 4 RX address, upper bytes shared with pipe 1.
#define RX_ADDR_P5 0x0F //Pipe 5 RX address, upper bytes shared with pipe 1.
#define TX_ADDR 0x10    //TX address, least significant byte first. Match RX pipe 0 for ACKs.
#define RX_PW_P0 0x11   //Pipe 0 payload width in bytes, range 1 to 32.
#define RX_PW_P1 0x12   //Pipe 1 payload width in bytes, range 1 to 32.
#define RX_PW_P2 0x13   //Pipe 2 payload width in bytes, range 1 to 32.
#define RX_PW_P3 0x14   //Pipe 3 payload width in bytes, range 1 to 32.
#define RX_PW_P4 0x15   //Pipe 4 payload width in bytes, range 1 to 32.
#define RX_PW_P5 0x16   //Pipe 5 payload width in bytes, range 1 to 32.
// RX FIFO empty and full flags in bits 0 and 1.
// TX FIFO empty, full and reuse flags in bits 4 through 6.
#define FIFO_STATUS 0x17
/**********************************************************************************************************/
#define MODEL_RX 1  //Radio mode
#define MODEL_TX 2  //Radio mode
#define MODEL_RX2 3 //Radio operating mode
#define MODEL_TX2 4 //Radio operating mode

//nRF24L01 driver functions
void NRF24L01_Configuration(void);                                           //Initialize the nRF24L01
void RX_Mode(void);                                                          //Receive mode
void TX_Mode(void);                                                          //Transmit mode
uint8_t NRF24L01_Write_Buf(uint8_t regaddr, uint8_t *pBuf, uint8_t datalen); //Write data block
uint8_t NRF24L01_Read_Buf(uint8_t regaddr, uint8_t *pBuf, uint8_t datalen);  //Read data block
uint8_t NRF24L01_Read_Reg(uint8_t regaddr);                                  //Read register
uint8_t NRF24L01_Write_Reg(uint8_t regaddr, uint8_t data);                   //Write register
uint8_t NRF24L01_Check(void);                                                //Probe the radio
uint8_t NRF24L01_TxPacket(uint8_t *txbuf);                                   //Transmit one packet
uint8_t NRF24L01_RxPacket(uint8_t *rxbuf);
//Receive one packet
extern uint8_t NRF_SSI, NRF_SSI_CNT; //Radio status
extern uint8_t _CH;                  // Device-derived radio channel
extern uint16_t Nrf_Erro;
extern uint8_t MPU_Err, NRF_Err, SPL_Err;
void ANO_NRF_Init(uint8_t model, uint8_t ch);
void ANO_NRF_Check_Event(void);
uint8_t NRF_Connect(void); //1KHZ
extern void NRF24L01_init(void);
void ANO_NRF_TxPacket_AP(uint8_t *tx_buf, uint8_t len);

#endif
