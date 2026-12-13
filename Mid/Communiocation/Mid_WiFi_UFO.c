#include "Mid_WiFi_UFO.h"
#include "Mid_Receiver.h"
#include "Mid_ANO_DT.h"
#include "Mid_FlightData.h"
#include "Mid_Math.h"

////////////////////////////////////////////////////
//Wi-Fi UFO protocol
////////////////////////////////////////////////////
static uint8_t wifi_RxBuffer[8];
uint16_t WIFI_UFO_Err;
uint8_t WIFI_SSI, WIFI_SSI_CNT; //Wi-Fi signal

static uint8_t wifi_PUI = 0;

//Wi-Fi receive handler
void WIFI_UFO_Data_Receive_Prepare(uint8_t data)
{
    static uint8_t _data_cnt = 0;
    static uint8_t state = 0;

    if(state == 0 && data == 0x66)
    {
        state = 1;
        wifi_RxBuffer[0] = data;
    }
    else if(state == 1)
    {
        wifi_RxBuffer[_data_cnt++] = data;
    }

    if(_data_cnt == 7)
    {
        state = 0;
        _data_cnt = 0;
        if(data == 0x99)
        {
            WIFI_UFO_Err = 0;
        }
    }
}

///////////////////////////////////////////////

static void Key_Function(uint8_t key) //Decode Wi-Fi buttons.
{
    static uint8_t temp;

    if(temp != Remote.AUX2) //Check flags.
    {
        switch(temp)
        {
            case 1: //Takeoff request in altitude hold mode
                //				if(fly_ready==0)
                //				{
                //					fly_ready = 1;
                //					high_start = HIGH_START;
                //				}
                break;
            case 2: //Landing request in altitude hold mode
                //				if(fly_ready==1)
                //				{
                //					auto_landing = 1;
                //				}
                break;
            case 8: //Flip button toggles 8 and 0.
                wifi_PUI = 1;
                break;
            case 16: //Headless mode toggles 16 and 0.

                break;
            case 128: //Emergency stop sends 128 three times.

                break;
            default:
                wifi_PUI = 0;
                break;
        }
        temp = Remote.AUX2;
    }
}

static uint8_t wifi_RxBuffer22[8];

//Decode camera app commands.

//Wi-Fi example frame 66 80 80 00 80 00 80 99
void WIFI_UFO_Data_Receive_Anl(uint8_t *data_buf, uint8_t num)
{
    flag.NS = 2; //Input source 1 = radio, 2 = Wi-Fi, 3 = Bluetooth
                 /////////////////////////////////////////////////////
    //Remote control channels
    Remote.thr = ((float)*(data_buf + 2) / 256) * 1000 + 1000;
    Remote.thr = LIMIT(Remote.thr, 1000, 2000);
    Remote.yaw = ((float)*(data_buf + 3) * 3.90625) + 1000;
    Remote.yaw = LIMIT(Remote.yaw, 1000, 2000);
    //  Remote.roll = (((float)*(data_buf+0)-88)*12.5) + 1000;//12.5
    Remote.roll = (((float)*(data_buf + 0) / 256) * 1000) + 1000; //
    Remote.roll = LIMIT(Remote.roll, 1000, 2000);
    //	Remote.pitch = (((float)*(data_buf+1)-88)*12.5)+ 1000;//12.5
    Remote.pitch = (((float)*(data_buf + 1) / 256) * 1000) + 1000; //
    Remote.pitch = LIMIT(Remote.pitch, 1000, 2000);

    wifi_RxBuffer22[0] = ((float)*(data_buf + 0));

    wifi_RxBuffer22[1] = ((float)*(data_buf + 1));

    wifi_RxBuffer22[2] = ((float)*(data_buf + 2));

    wifi_RxBuffer22[3] = ((float)*(data_buf + 3));

    wifi_RxBuffer22[4] = ((float)*(data_buf + 4));

    wifi_RxBuffer22[5] = ((float)*(data_buf + 5));

    wifi_RxBuffer22[6] = ((float)*(data_buf + 6));

    wifi_RxBuffer22[7] = ((float)*(data_buf + 7));

    //////////////////////////////////////////////////////
    //Status flags
    Remote.AUX2 = *(data_buf + 4);
    //	LIMIT(Remote.AUX2,1000,2000);
    Key_Function(Remote.AUX2);
}

//Check Wi-Fi connection.
uint8_t WIFI_UFO_Connect(void)
{
    static uint8_t Connect_flag;
    static uint8_t count10 = 0;
    WIFI_UFO_Err++;
    if(WIFI_UFO_Err == 1) //Reset in receive handler.
    {
        WIFI_UFO_Data_Receive_Anl(wifi_RxBuffer, 8);
        WIFI_SSI_CNT++;
        Connect_flag = 1;
        count10++;
        if(count10 >= 2)
        {
            count10 = 0;
            if(wifi_PUI == 1)
            {
                //				printf("Remote.thr: %d  Remote.yaw: %d  Remote.roll: %d   Remote.pitch: %d  \r\n",Remote.thr,Remote.yaw,Remote.roll,Remote.pitch);  // UART diagnostic output
            }
            //			printf("rxbuf0: %d  rxbuf1: %d  rxbuf2: %d  rxbuf3: %d   rxbuf4: %d  rxbuf5: %d  rxbuf6: %d   rxbuf7: %d   \r\n",wifi_RxBuffer22[0],wifi_RxBuffer22[1],wifi_RxBuffer22[2],wifi_RxBuffer22[3],wifi_RxBuffer22[4],wifi_RxBuffer22[5],wifi_RxBuffer22[6],wifi_RxBuffer22[7]);  // UART diagnostic output
        }
    }
    if(WIFI_UFO_Err >= 30)
    {
        WIFI_UFO_Err = 1;
        Connect_flag = 0;
        flag.NS = 0;
        //		printf("Wi-Fi packet loss \r\n"); // UART diagnostic output
    }
    return Connect_flag;
}
