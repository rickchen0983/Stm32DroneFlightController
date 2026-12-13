#pragma once
#include "Driver_Board.h"
void IIC_Init(void);
int8_t IIC_Write_One_Byte(uint8_t addr, uint8_t reg, uint8_t data);
int8_t IIC_Read_One_Byte(uint8_t addr, uint8_t reg);
int8_t IIC_read_Bytes(uint8_t addr, uint8_t reg, uint8_t *data, uint8_t len);
