#pragma once
#include <stdint.h>

// These values are row indices in the labels table in Driver_LCD_Status.c.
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

// Call after SysTick starts. Returns 1 when the LCD is enabled and ready.
uint8_t lcd_init(void);
// Request a six-character status label without waiting for the next frame.
void lcd_show(LcdStatus status);
// Call every 500 ms while at least one fault is present.
void lcd_fault(uint8_t imu_error, uint8_t radio_error);
// Select the runtime label from link, arming, output and motor command state.
void lcd_update(uint8_t link, uint8_t armed, uint8_t outputs_enabled, uint8_t motor_command);
