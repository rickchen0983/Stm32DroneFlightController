#pragma once
#include <stdint.h>

typedef enum
{
    LCD_BOOT,
    LCD_CAL,
    LCD_WAIT_RC,
    LCD_LOST,
    LCD_READY,
    LCD_TEST,
    LCD_ARMED,
    LCD_FLY,
    LCD_MPU_ERROR,
    LCD_RF_ERROR
} LcdStatus;

uint8_t lcd_init(void);
void lcd_show(LcdStatus status);
void lcd_fault(uint8_t imu_error, uint8_t radio_error);
void lcd_update(uint8_t link, uint8_t armed, uint8_t outputs_enabled, uint8_t motor_command);
