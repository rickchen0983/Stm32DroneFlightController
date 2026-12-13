#ifndef __ANO_DataTransfer_H
#define __ANO_DataTransfer_H

#include "Driver_Board.h"

typedef struct
{
    uint8_t msg_id;
    uint8_t msg_data;
    uint8_t send_version;
    uint8_t send_status;
    uint8_t send_senser;
    uint8_t send_senser2;
    uint8_t send_pid;
    uint8_t send_rcdata;
    uint8_t send_offset;
    uint8_t send_motopwm;
    uint8_t send_power;
    uint8_t send_user;
    uint8_t send_speed;
    uint8_t send_location;

} dt_flag_t;

extern uint8_t ult_ok, Locat_Err, Flow_Err;
extern dt_flag_t f;
extern uint8_t data_to_send[50];
extern uint8_t cnt, yaw_lock, Send_Check;

void ANO_DT_Data_Exchange(void);
void ANO_DT_Data_Receive_Prepare(uint8_t data);
void ANO_DT_Data_Receive_Anl(uint8_t *data_buf, uint8_t num);
void ANO_DT_Send_Version(uint8_t hardware_type, uint16_t hardware_ver, uint16_t software_ver, uint16_t protocol_ver,
                         uint16_t bootloader_ver);
void ANO_DT_Send_Status(float angle_rol, float angle_pit, float angle_yaw, int32_t alt, uint8_t fly_model,
                        uint8_t armed);
void ANO_DT_Send_Senser(int16_t a_x, int16_t a_y, int16_t a_z, int16_t g_x, int16_t g_y, int16_t g_z, int16_t m_x,
                        int16_t m_y, int16_t m_z);
void ANO_DT_Send_Senser2(int32_t bar_alt, uint16_t csb_alt);
void ANO_DT_Send_RCData(uint16_t thr, uint16_t yaw, uint16_t rol, uint16_t pit, uint16_t aux1, uint16_t aux2,
                        uint16_t aux3, uint16_t aux4, uint16_t aux5, uint16_t aux6);
void ANO_DT_Send_Power(uint16_t votage, uint16_t current, uint8_t flag0, uint8_t flag1, uint16_t flag2, uint16_t flag3);
void ANO_DT_Send_MotoPWM(uint16_t m_1, uint16_t m_2, uint16_t m_3, uint16_t m_4, uint16_t m_5, uint16_t m_6,
                         uint16_t m_7, uint16_t m_8);
void ANO_DT_Send_PID(uint8_t group, int16_t p1_p, int16_t p1_i, int16_t p1_d, int16_t p2_p, int16_t p2_i, int16_t p2_d,
                     int16_t p3_p, int16_t p3_i, int16_t p3_d);
void ANO_DT_Send_User(void);
void ANO_DT_Send_Speed(float, float, float);
void ANO_DT_Send_Location(void);
void ANO_DT_Send_speed(uint16_t speed_rol_x, uint16_t speed_pit_y, uint16_t speed_z);
void Flag_Check(void);
#endif
