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
#include "Mid_FlightData.h"
#include "Mid_NRF24L01.h"
#include "Driver_SPI.h"
#include <string.h>
#include "Driver_LED.h"
#include "Mid_ANO_DT.h"
#include "Mid_System.h"

#define RX_DR 6 //
#define TX_DS 5
#define MAX_RT 4

uint8_t NRF_SSI, NRF_SSI_CNT; //Radio status
uint16_t Nrf_Erro = 2;

uint8_t _CH;
uint8_t NRF24L01_2_RXDATA[RX_PLOAD_WIDTH]; //nRF24L01 receive buffer
uint8_t NRF24L01_2_TXDATA[RX_PLOAD_WIDTH]; //nRF24L01 transmit buffer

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
