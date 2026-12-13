#pragma once
#include <stdint.h>

int8_t mpu6050_rest(void);
int8_t mpu6050_configure(void);
int8_t mpu6050_read_raw(uint8_t buffer[12]);
