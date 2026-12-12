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
#include "ALL_DATA.h"
#include "nrf24l01.h"
#include "control.h"
#include <math.h>
#include "myMath.h"
#include "LED.h"
#include "Remote.h"
#include "WIFI_UFO.h"
#include "ALL_DATA.h"
#include "ANO_DT.h"

#define SUCCESS 0
#undef FAILED
#define FAILED 1

uint16_t test_flag, set_flag;

#if RECEIVER_TYPE != RX_NRF24
#include "rc_decoder.h"
#if RECEIVER_TYPE == RX_ELRS_CRSF
#include "crsf.h"
#define rc_decode crsf_decode
#elif RECEIVER_TYPE == RX_FRSKY_SBUS
#include "sbus.h"
#define rc_decode sbus_decode
#elif RECEIVER_TYPE == RX_FLYSKY_IBUS
#include "ibus.h"
#define rc_decode ibus_decode
#endif

#if RX_ROLL_CH < 1 || RX_ROLL_CH > 4 || RX_PITCH_CH < 1 || RX_PITCH_CH > 4 || RX_THROTTLE_CH < 1 || RX_THROTTLE_CH > 4 || RX_YAW_CH < 1 || RX_YAW_CH > 4 || RX_ARM_CH < 5 || RX_ARM_CH > 10
#error Check serial channel indices
#endif

#if ((1 << RX_ROLL_CH) | (1 << RX_PITCH_CH) | (1 << RX_THROTTLE_CH) | (1 << RX_YAW_CH)) != 30
#error Primary channel indices must be distinct
#endif

typedef struct
{
    uint8_t value;
    uint8_t gap;
    uint32_t ms;
} SerialByte;

static volatile SerialByte queue[256];
static volatile uint8_t put_rc, take_rc, uart_fault;
static RcDecoder decoder;
static volatile uint8_t arm_low_seen;
static uint8_t fresh_control;
volatile uint32_t rx_good_frames, rx_bad_frames, rx_failsafes;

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

void serial_receiver_init(void)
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
    NRF_Err = 0; // Legacy hardware fault flag. Link presence is tracked separately.
}

void serial_receiver_reset(void)
{
    arm_low_seen = 0;
}

static void serial_loss(void)
{
    pwm_stop();
    fresh_control = 0;
    Remote.thr = 1000;
    Remote.roll = Remote.pitch = Remote.yaw = 1500;
    LED.status = AllFlashLight;
    rx_failsafes++;
}

static void accept_frame(uint32_t ms)
{
    const uint16_t *ch = decoder.channel;
    Remote.roll = ch[RX_ROLL_CH - 1];
    Remote.pitch = ch[RX_PITCH_CH - 1];
    Remote.thr = ch[RX_THROTTLE_CH - 1];
    Remote.yaw = ch[RX_YAW_CH - 1];
    Remote.AUX1 = ch[4];
    Remote.AUX2 = ch[5];
    Remote.AUX3 = ch[6];
    Remote.AUX4 = ch[7];
    Remote.AUX5 = ch[8];
    Remote.AUX6 = ch[9];
    Remote.AUX7 = ch[10];

    // A high switch at startup or after loss must never arm the controller.
    uint16_t arm = ch[RX_ARM_CH - 1];
    if(arm < 1700)
    {
        if(ALL_flag.unlock)
        {
            pwm_stop();
            LED.status = AllFlashLight;
        }
        arm_low_seen = arm < 1300 && Remote.thr <= 1050;
    }
    else
    {
        if(arm_low_seen && Remote.thr <= 1050 && !MPU_Err && !NRF_Err)
        {
            ALL_flag.unlock = 1;
            LED.status = AlwaysOn;
        }
        arm_low_seen = 0;
    }
    radio_received_at(ms);
    fresh_control = 1;
    rx_good_frames++;
    if(NRF_SSI_CNT < 255)
    {
        NRF_SSI_CNT++;
    }
}

void serial_receiver_poll(void)
{
    // Drain only bytes already queued so a busy UART cannot starve the scheduler.
    uint8_t end = put_rc;
    while(take_rc != end || uart_fault)
    {
        if(uart_fault)
        {
            uart_fault = 0;
            take_rc = put_rc;
            decoder.used = 0;
            rx_bad_frames++;
            serial_loss();
            return;
        }
        SerialByte item = queue[take_rc];
        take_rc++;
        if(item.gap)
        {
            decoder.used = 0;
        }
        if(SysTick_count - item.ms > 10u)
        {
            decoder.used = 0;
            serial_loss();
            take_rc = put_rc;
            return;
        }
        RcResult result = rc_decode(&decoder, item.value);
        if(result == RX_FAILSAFE)
        {
            serial_loss();
            take_rc = put_rc;
            return;
        }
        if(result == RX_INVALID)
        {
            rx_bad_frames++;
        }
        if(result == RX_CHANNELS)
        {
            accept_frame(item.ms);
        }
    }
}
#endif

#if RECEIVER_TYPE == RX_NRF24
void Rc_Connect(void)
{
    //Control source priority
    //Radio first, Wi-Fi second
    if(NRF_Connect() == 0)
    {
        if(WIFI_UFO_Connect() == 0)
        {
        }
    }
}

/*****************************************************************************************
 *  Process channel data
 * @param[in] 
 * @param[out] 
 * @return     
 ******************************************************************************************/
uint8_t RC_rxData[32];
void remote_unlock(void);
#endif

void RC_Analy(void)
{
#if RECEIVER_TYPE == RX_NRF24
    static uint16_t cnt, cnt_tmp;
    /*             Receive  and check RC data                               */
    //	static uint8_t Connect_flag;
    ///Select flight mode

    //Control source priority
    if(Nrf_Erro == 1 || WIFI_UFO_Err == 1)
#else
    if(fresh_control && radio_link_valid())
#endif
    {

        {
            const float roll_pitch_ratio = 0.04f;

            pidPitch.desired = -(Remote.pitch - 1500) * roll_pitch_ratio;
            pidRoll.desired = -(Remote.roll - 1500) * roll_pitch_ratio;

            if(Remote.yaw > 1820)
            {
                pidYaw.desired -= 0.75f;
            }
            else if(Remote.yaw < 1180)
            {
                pidYaw.desired += 0.75f;
            }
        }
#if RECEIVER_TYPE == RX_NRF24
        remote_unlock(); // Check arming state
    }
    //Legacy link-loss handling follows.
    //The L476 output guard checks the last valid RC frame separately.
    //Loss of thrust can cause a fall.
    else
    {
        cnt++;
        if(cnt > 800) //Legacy link-loss counter and throttle reduction
        {

            Remote.roll = 1500; //Center channel 1.
            Remote.roll = LIMIT(Remote.roll, 1000, 2000);
            Remote.pitch = 1500; //Center channel 2.
            Remote.pitch = LIMIT(Remote.pitch, 1000, 2000);
            Remote.yaw = 1500; //Center channel 4.
            Remote.yaw = LIMIT(Remote.yaw, 1000, 2000);
            if(Remote.thr < 1030) //Check throttle.
            {
                cnt = 0;
                Remote.thr = 1000;          //Set throttle to minimum.
                ALL_flag.unlock = 0;        //Leave control mode
                LED.status = AllFlashLight; //Start flashing LEDs.
                NRF24L01_init();            //Reinitialize radio.
            }
            else
            {
                cnt = 810;
                if(cnt_tmp++ > 100) //Throttle reduction interval
                {
                    cnt_tmp = 0;
                    //							printf("Remote.thr: %d  \r\n",Remote.thr);				// UART diagnostic output
                    Remote.thr = Remote.thr - 20; //Gradually reduce throttle on channel 3.
                }
            }
            Remote.thr = LIMIT(Remote.thr, 1000, 2000);
        }
#else
        fresh_control = 0;
#endif
    }
}

/*****************************************************************************************
 *  Check arming state
 * @param[in] 
 * @param[out] 
 * @return     
 ******************************************************************************************/
#if RECEIVER_TYPE == RX_NRF24
void remote_unlock(void) //Decode the arming sequence.
{
    volatile static uint8_t status = WAITING_1;
    static uint16_t cnt = 0;

    if(Remote.thr < 1200 && Remote.yaw > 1800) //Disarm with the throttle stick in the lower right corner.
    {
        status = EXIT_255;
    }

    switch(status)
    {
        case WAITING_1:           //Wait for arming
            if(Remote.thr < 1150) //Arming sequence: low, high, then low throttle. LEDs stop flashing when armed.
            {
                status = WAITING_2;
            }
            break;
        case WAITING_2:
            if(Remote.thr > 1800) //High throttle phase
            {
                static uint8_t cnt = 0;
                cnt++;
                if(cnt > 5) //Require a sustained high input to reject transmitter startup transients.
                {
                    cnt = 0;
                    status = WAITING_3;
                }
            }
            break;
        case WAITING_3:
            if(Remote.thr < 1150) //Low throttle phase
            {
                status = WAITING_4; //Arming flag
            }
            break;
        case WAITING_4: //Arming complete
            ALL_flag.unlock = 1;
            status = PROCESS_31;
            LED.status = AlwaysOn;
            break;
        case PROCESS_31: //Enter armed state
            if(Remote.thr < 1020)
            {
                if(cnt++ > 2000) // Disarm after prolonged idle throttle.
                {
                    status = EXIT_255;
                }
            }
            else if(!ALL_flag.unlock) //Other conditions lock
            {
                status = EXIT_255;
            }
            else
            {
                cnt = 0;
            }
            break;
        case EXIT_255:                  //Enter disarmed state
            LED.status = AllFlashLight; //exit
            cnt = 0;
            LED.FlashTime = 300; //300*3ms
            ALL_flag.unlock = 0;
            status = WAITING_1;
            break;
        default:
            status = EXIT_255;
            break;
    }
}

/***********************END OF FILE*************************************/

#endif
