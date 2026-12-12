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
#include "ALL_DATA.h"
#include "nrf24l01.h"
#include "SPI.h"
#include <string.h>
#include "LED.h"
#include "ANO_DT.h"
#include "sys.h"

#undef SUCCESS
#define SUCCESS 0
#undef FAILED
#define FAILED 1

#define MAX_TX 0x10 //Retry limit interrupt
#define TX_OK 0x20  //Transmit complete interrupt
#define RX_OK 0x40  //Receive interrupt

//**************************************************************************************
//*********************************************NRF24L01*************************************
#define RX_DR 6 //
#define TX_DS 5
#define MAX_RT 4

uint8_t MPU_Err = 1, NRF_Err = 1, SPL_Err = 1;
uint8_t NRF_SSI, NRF_SSI_CNT; //Radio status
uint16_t Nrf_Erro = 2;

uint8_t _CH;
uint8_t NRF24L01_2_RXDATA[RX_PLOAD_WIDTH]; //nRF24L01 receive buffer
uint8_t NRF24L01_2_TXDATA[RX_PLOAD_WIDTH]; //nRF24L01 transmit buffer

//Radio pairing addresses
const uint8_t TX_ADDRESS[] = {0xAA, 0xBB, 0xCC, 0x00, 0x01}; //Local address
const uint8_t RX_ADDRESS[] = {0xAA, 0xBB, 0xCC, 0x00, 0x01}; //Receive address for pipe 0

//////////////////////////////////////////////////////////////////////////////////////////////////////////

//nRF24L01 control pins
#define Set_NRF24L01_CSN (NRF_CSN_GP->BSRR = NRF24L01_CSN) //
#define Clr_NRF24L01_CSN (NRF_CSN_GP->BRR = NRF24L01_CSN)  //
#define Set_NRF24L01_CE (NRF_CE_GP->BSRR = NRF24L01_CE)    //
#define Clr_NRF24L01_CE (NRF_CE_GP->BRR = NRF24L01_CE)     //

void NRF24L01_Configuration(void)
{
    SPI_Config();
}

uint8_t NRF24L01_Check(void)
{
    uint8_t buf[5] = {0XA5, 0XA5, 0XA5, 0XA5, 0XA5};
    uint8_t buf1[5];
    uint8_t i;
    NRF24L01_Write_Buf(SPI_WRITE_REG + TX_ADDR, buf, 5); //Write a five-byte address.
    NRF24L01_Read_Buf(TX_ADDR, buf1, 5);                 //Read back the address.
    for(i = 0; i < 5; i++)
    {
        if(buf1[i] != 0XA5)
        {
            break;
        }
    }
    if(i != 5)
    {
        return 1; //Radio not detected
    }
    return 0; //Radio detected
}

//Write a register over SPI.
uint8_t NRF24L01_Write_Reg(uint8_t regaddr, uint8_t data)
{
    uint8_t status;
    Clr_NRF24L01_CSN;         //Select radio
    status = SPI_RW(regaddr); //Send register address
    SPI_RW(data);             //Write register value
    Set_NRF24L01_CSN;         //Deselect radio
    return (status);          //Return status
}

//Read the register at regaddr.
uint8_t NRF24L01_Read_Reg(uint8_t regaddr)
{
    uint8_t reg_val;
    Clr_NRF24L01_CSN;       //Select radio
    SPI_RW(regaddr);        //Send register address
    reg_val = SPI_RW(0XFF); //Read register value
    Set_NRF24L01_CSN;       //Deselect radio
    return (reg_val);       //Return status
}

//Read a block starting at the selected address.
//*pBuf points to the data buffer.
//Return the status byte.
uint8_t NRF24L01_Read_Buf(uint8_t regaddr, uint8_t *pBuf, uint8_t datalen)
{
    uint8_t status, u8_ctr;
    Clr_NRF24L01_CSN;         //Select radio
    status = SPI_RW(regaddr); //Send the register address and capture status.
    for(u8_ctr = 0; u8_ctr < datalen; u8_ctr++)
    {
        pBuf[u8_ctr] = SPI_RW(0XFF); //Read data
    }
    Set_NRF24L01_CSN; //End SPI transaction
    return status;    //Return status
}

//Write a block starting at the selected address.
//*pBuf points to the data buffer.
//Return the status byte.
uint8_t NRF24L01_Write_Buf(uint8_t regaddr, uint8_t *pBuf, uint8_t datalen)
{
    uint8_t status, u8_ctr;
    Clr_NRF24L01_CSN;         //Select radio
    status = SPI_RW(regaddr); //Send the register address and capture status.
    for(u8_ctr = 0; u8_ctr < datalen; u8_ctr++)
    {
        SPI_RW(*pBuf++); //Write data
    }
    Set_NRF24L01_CSN; //End SPI transaction
    return status;    //Return status
}

//Send one packet
//txbuf points to the outgoing packet.
//Return transmission status.
uint8_t NRF24L01_TxPacket(uint8_t *txbuf)
{
    uint8_t state;
    Clr_NRF24L01_CE;
    NRF24L01_Write_Buf(WR_TX_PLOAD, txbuf, TX_PLOAD_WIDTH); //Load TX payload
    Set_NRF24L01_CE;                                        //Start transmission
    uint32_t start = GetSysTime_us();
    while(!(NRF24L01_Read_Reg(STATUS) & 0x30))
    {
        if(GetSysTime_us() - start > 15000)
        {
            return FAILED; //Wait for completion
        }
    }
    state = NRF24L01_Read_Reg(STATUS);                 //Read status
    NRF24L01_Write_Reg(SPI_WRITE_REG + STATUS, state); //Clear TX_DS or MAX_RT
    if(state & MAX_TX)                                 //Retry limit reached
    {
        NRF24L01_Write_Reg(FLUSH_TX, 0xff); //Flush TX FIFO
        return MAX_TX;
    }
    if(state & TX_OK) //Transmission complete
    {
        return SUCCESS;
    }
    return FAILED; //Transmission failed
}

//Send one packet
//txbuf points to the outgoing packet.
//Return zero on success or an error code.
uint8_t NRF24L01_RxPacket(uint8_t *rxbuf)
{
    uint8_t state;
    state = NRF24L01_Read_Reg(STATUS);                 //Read status
    NRF24L01_Write_Reg(SPI_WRITE_REG + STATUS, state); //Clear TX_DS or MAX_RT
    if(state & RX_OK)                                  //Payload received
    {
        NRF24L01_Read_Buf(RD_RX_PLOAD, rxbuf, RX_PLOAD_WIDTH); //Read payload
        NRF24L01_Write_Reg(FLUSH_RX, 0xff);                    //Flush RX FIFO
        return SUCCESS;
    }
    return FAILED; //No payload received
}

//Configure the radio as a receiver.
//Set RX address, payload width, RF channel, data rate and LNA gain.
//Raising CE activates reception.
void RX_Mode(void)
{
    Clr_NRF24L01_CE;
    //Write RX address
    NRF24L01_Write_Buf(SPI_WRITE_REG + RX_ADDR_P0, (uint8_t *)RX_ADDRESS, RX_ADR_WIDTH);

    //Enable automatic acknowledgement on pipe 0.
    NRF24L01_Write_Reg(SPI_WRITE_REG + EN_AA, 0x01);
    //Enable pipe 0.
    NRF24L01_Write_Reg(SPI_WRITE_REG + EN_RXADDR, 0x01);
    //Set RF channel
    NRF24L01_Write_Reg(SPI_WRITE_REG + RF_CH, 45); //Match the channel to the controller.
                                                   //Set payload width for pipe 0.
    NRF24L01_Write_Reg(SPI_WRITE_REG + RX_PW_P0, RX_PLOAD_WIDTH);
    //0 dBm, 2 Mbps, high LNA gain
    NRF24L01_Write_Reg(SPI_WRITE_REG + RF_SETUP, 0x0f);
    //Power up in receive mode with 16-bit CRC.
    NRF24L01_Write_Reg(SPI_WRITE_REG + NCONFIG, 0x0f);
    //Raise CE for reception.
    Set_NRF24L01_CE;
}

//Configure the radio as a transmitter.
//Set TX address and ACK receive address.
//Configure RF channel, data rate, LNA, power and CRC.
//Raising CE activates reception.
//Pulse CE high for at least 10 us.
void TX_Mode(void)
{
    Clr_NRF24L01_CE;
    //Write TX address
    NRF24L01_Write_Buf(SPI_WRITE_REG + TX_ADDR, (uint8_t *)TX_ADDRESS, TX_ADR_WIDTH);
    //Match RX pipe 0 to TX for acknowledgements.
    NRF24L01_Write_Buf(SPI_WRITE_REG + RX_ADDR_P0, (uint8_t *)RX_ADDRESS, RX_ADR_WIDTH);

    //Enable automatic acknowledgement on pipe 0.
    NRF24L01_Write_Reg(SPI_WRITE_REG + EN_AA, 0x01);
    //Enable pipe 0.
    NRF24L01_Write_Reg(SPI_WRITE_REG + EN_RXADDR, 0x01);
    //Retry interval 500 us, maximum 10 retries
    NRF24L01_Write_Reg(SPI_WRITE_REG + SETUP_RETR, 0x1a);
    //Select RF channel
    NRF24L01_Write_Reg(SPI_WRITE_REG + RF_CH, 45);      //Match the channel to the controller.
                                                        //0 dBm, 2 Mbps, high LNA gain
    NRF24L01_Write_Reg(SPI_WRITE_REG + RF_SETUP, 0x0f); //0x27  250K   0x07 1M
    //Power up in transmit mode with 16-bit CRC and interrupts enabled.
    NRF24L01_Write_Reg(SPI_WRITE_REG + NCONFIG, 0x0e);
    // Raise CE to start transmission.
    Set_NRF24L01_CE;
}

void ANO_NRF_TxPacket_AP(uint8_t *tx_buf, uint8_t len)
{
    Clr_NRF24L01_CE;                       //Standby I
    NRF24L01_Write_Buf(0xa8, tx_buf, len); //Load payload
    Set_NRF24L01_CE;
}

void ANO_NRF_Init(uint8_t model, uint8_t ch)
{
    Clr_NRF24L01_CE;

    NRF24L01_Write_Buf(SPI_WRITE_REG + RX_ADDR_P0, (uint8_t *)RX_ADDRESS, RX_ADR_WIDTH); //Write RX address
    NRF24L01_Write_Buf(SPI_WRITE_REG + TX_ADDR, (uint8_t *)TX_ADDRESS, TX_ADR_WIDTH);    //Write TX address
    NRF24L01_Write_Reg(SPI_WRITE_REG + EN_AA, 0x01);                                     //Enable pipe 0
    NRF24L01_Write_Reg(SPI_WRITE_REG + EN_RXADDR, 0x01);                                 //Enable pipe 0
    NRF24L01_Write_Reg(SPI_WRITE_REG + SETUP_RETR, 0x1a); //Retry interval 500 us, maximum 10 retries
    NRF24L01_Write_Reg(SPI_WRITE_REG + RF_CH, ch);        //RF channel
    NRF24L01_Write_Reg(SPI_WRITE_REG + RF_SETUP, 0x0f);   //0 dBm, 2 Mbps, high LNA gain
    //Write_Reg(NRF_WRITE_REG+RF_SETUP,0x07); 												// 0 dBm, 1 Mbps
    //Write_Reg(NRF_WRITE_REG+RF_SETUP,0x27); 												// 0 dBm, 250 kbps
    /////////////////////////////////////////////////////////
    if(model == 1) //RX
    {
        NRF24L01_Write_Reg(SPI_WRITE_REG + RX_PW_P0, RX_PLOAD_WIDTH); //Pipe 0 payload width
        NRF24L01_Write_Reg(SPI_WRITE_REG + NCONFIG, 0x0f);            // Interrupts enabled, 16-bit CRC
    }
    else if(model == 2) //TX
    {
        NRF24L01_Write_Reg(SPI_WRITE_REG + RX_PW_P0, RX_PLOAD_WIDTH); //Pipe 0 payload width
        NRF24L01_Write_Reg(SPI_WRITE_REG + NCONFIG, 0x0e);            // Interrupts enabled, 16-bit CRC
    }
    else if(model == 3) //RX2
    {
        NRF24L01_Write_Reg(FLUSH_TX, 0xff);
        NRF24L01_Write_Reg(FLUSH_RX, 0xff);
        NRF24L01_Write_Reg(SPI_WRITE_REG + NCONFIG, 0x0f); // Interrupts enabled, 16-bit CRC

        NRF24L01_Write_Reg(SPI_WRITE_REG + 0x1d, 0x06);
        if((NRF24L01_Read_Reg(0x1d) & 6) != 6)
        {
            Clr_NRF24L01_CSN;
            SPI_RW(0x50);
            SPI_RW(0x73);
            Set_NRF24L01_CSN;
        }
        NRF24L01_Write_Reg(SPI_WRITE_REG + 0x1c, 0x01);
        NRF24L01_Write_Reg(SPI_WRITE_REG + 0x1d, 0x06);
    }
    else //TX2
    {
        NRF24L01_Write_Reg(SPI_WRITE_REG + NCONFIG, 0x0e); // Interrupts enabled, 16-bit CRC
        NRF24L01_Write_Reg(FLUSH_TX, 0xff);
        NRF24L01_Write_Reg(FLUSH_RX, 0xff);

        NRF24L01_Write_Reg(SPI_WRITE_REG + 0x1d, 0x06);
        if((NRF24L01_Read_Reg(0x1d) & 6) != 6)
        {
            Clr_NRF24L01_CSN;
            SPI_RW(0x50);
            SPI_RW(0x73);
            Set_NRF24L01_CSN;
        }
        NRF24L01_Write_Reg(SPI_WRITE_REG + 0x1c, 0x01);
        NRF24L01_Write_Reg(SPI_WRITE_REG + 0x1d, 0x06);
    }
    Set_NRF24L01_CE;
}

void NRF24L01_init(void)
{
    NRF24L01_Configuration();

    bLED_H(); //Front LED off
    aLED_H(); //Front LED off
    fLED_L(); //Rear LED on
    hLED_L(); //Rear LED on
    NRF_Err = 1;
    GetLockCode();
    _CH = ST_CpuID % 0x7E;
    if(NRF24L01_Check() == FAILED)
    {
        return;
    }
    ANO_NRF_Init(MODEL_RX2, 0);
    delay_ms(3);
    if((NRF24L01_Read_Reg(0x1d) & 6) != 6)
    {
        return;
    }
    NRF_Err = 0;
}

//////////////////////////////////////////////////////////////

void ANO_NRF_Check_Event(void)
{
    uint8_t sta = NRF24L01_Read_Reg(SPI_READ_REG + STATUS); //Read receive status
    ////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////
    //printf("sta: %d   \r\n",sta);  // UART diagnostic output
    if(sta & (1 << RX_DR)) //Check for a received payload.
    {
        uint8_t rx_len = NRF24L01_Read_Reg(R_RX_PL_WID);
        if(rx_len >= 6 && rx_len <= 32)
        {
            NRF24L01_Read_Buf(RD_RX_PLOAD, NRF24L01_2_RXDATA, rx_len); //Read payload
            uint8_t *p = NRF24L01_2_RXDATA;
            if(p[0] == 0xaa && p[1] == 0xaf && p[3] + 5 <= rx_len && p[3] > 0)
            {
                uint8_t sum = 0;
                for(int i = 0; i < p[3] + 4; i++)
                {
                    sum += p[i];
                }
                if(sum == p[p[3] + 4])
                {
                    if(p[2] == 3 && p[3] == 20)
                    {
                        radio_received();
                    }
                    Nrf_Erro = 0;
                }
            }
        }
        else
        {
            NRF24L01_Write_Reg(FLUSH_RX, 0xff); //Flush receive buffer
        }
    }
    ////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////
    if(sta & (1 << TX_DS))
    {
    }
    ////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////
    if(sta & (1 << MAX_RT))
    {
        if(sta & 0x01) //TX FIFO FULL
        {
            NRF24L01_Write_Reg(FLUSH_TX, 0xff);
        }
    }
    ////////////////////////////////////////////////////////////////
    ////////////////////////////////////////////////////////////////
    NRF24L01_Write_Reg(SPI_WRITE_REG + STATUS, sta);
}

uint8_t NRF_Connect(void) //1KHZ
{
    static uint8_t Connect_flag;

    Nrf_Erro++;
    if(Nrf_Erro == 1)
    {
        ANO_DT_Data_Receive_Anl(NRF24L01_2_RXDATA, NRF24L01_2_RXDATA[3] + 5); //Decode the received radio frame.
        NRF_SSI_CNT++;
        //	printf("NRF_SSI_CNT: %d   \r\n",NRF_SSI_CNT);  // UART diagnostic output

        Connect_flag = 1;
    }
    if(Nrf_Erro >= 500)
    {
        Nrf_Erro = 1;
        Connect_flag = 0;
    }
    return Connect_flag;
}

/*********************END OF FILE******************************************************/

/*********************END OF FILE******************************************************/
