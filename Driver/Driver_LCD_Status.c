#include "Driver_LCD_Status.h"
#include "Driver_Board.h"

extern volatile uint32_t SysTick_count;

static uint8_t available;
static int previous = -1;

// Segment mapping and capital glyphs adapted from the STM32CubeL4 V1.18.0
// STM32L476G-Discovery glass LCD BSP, copyright (c) 2016 STMicroelectronics.
// See LCD-BSP-LICENSE.txt and Package_license.md. MB1184 revisions B and C.
// Rows select the six character positions from left to right.
// Each column maps one glyph bit (0..3) to a physical SEG line on the glass.
static const uint8_t segments[6][4] = {
    { 4, 23, 22,  3}, // Position 1
    { 6, 13, 12,  5}, // Position 2
    {15, 29, 28, 14}, // Position 3
    {31, 33, 32, 30}, // Position 4
    {35, 25, 24, 34}, // Position 5
    {17,  8,  9, 26}  // Position 6
};

// A through Z, one 16-bit pattern per letter. From high to low, each group
// of four bits controls the segments for COM0, COM1, COM2 and COM3.
static const uint16_t letters[26] = {
    0xFE00, // A
    0x6714, // B
    0x1D00, // C
    0x4714, // D
    0x9D00, // E
    0x9C00, // F
    0x3F00, // G
    0xFA00, // H
    0x0014, // I
    0x5300, // J
    0x9841, // K
    0x1900, // L
    0x5A48, // M
    0x5A09, // N
    0x5F00, // O
    0xFC00, // P
    0x5F01, // Q
    0xFC01, // R
    0xAF00, // S
    0x0414, // T
    0x5B00, // U
    0x18C0, // V
    0x5A81, // W
    0x00C9, // X
    0x0058, // Y
    0x05C0  // Z
};

// Indexed by LcdStatus. Keep this order in sync with Driver_LCD_Status.h.
// Each row holds six visible positions plus the terminating null byte.
static const char labels[][7] = {
    " BOOT ", " CAL  ", "NO RC ", " LOST ", "READY ",
    " TEST ", "ARMED ", " FLY  ", "MPUERR", "RF ERR"};

// Wait for all requested flags during initialization. Return 0 on timeout.
static uint8_t wait_bits(volatile uint32_t *reg, uint32_t mask, uint32_t timeout_ms)
{
    uint32_t start = SysTick_count;
    while((*reg & mask) != mask)
    {
        if(SysTick_count - start >= timeout_ms)
        {
            return 0;
        }
    }
    return 1;
}

static uint8_t lcd_clock(void)
{
    // The LCD and RTC share a clock selector. Never reset the backup domain.
    // Respect an existing clock selection. If unset, try LSE first and then LSI.
    uint32_t source = RCC->BDCR & RCC_BDCR_RTCSEL;
    if(source == 0 || source == RCC_BDCR_RTCSEL_0)
    {
        RCC->BDCR |= RCC_BDCR_LSEON;
        if(wait_bits(&RCC->BDCR, RCC_BDCR_LSERDY, 1500))
        {
            RCC->BDCR |= RCC_BDCR_RTCSEL_0;
            return 1;
        }
    }
    if(source == 0 || source == RCC_BDCR_RTCSEL_1)
    {
        RCC->CSR |= RCC_CSR_LSION;
        if(wait_bits(&RCC->CSR, RCC_CSR_LSIRDY, 100))
        {
            RCC->BDCR |= RCC_BDCR_RTCSEL_1;
            return 1;
        }
    }
    return 0;
}

// Route only the selected pins to the LCD peripheral via AF11.
static void lcd_pins(GPIO_TypeDef *port, uint16_t mask)
{
    for(uint32_t i = 0; i < 16; i++)
    {
        if(mask & (1u << i))
        {
            uint32_t shift = 2u * i;
            uint32_t af = 4u * (i % 8u);
            port->AFR[i / 8] = (port->AFR[i / 8] & ~(15u << af)) | (11u << af);
            port->OTYPER &= ~(1u << i);
            port->PUPDR &= ~(3u << shift);
            port->OSPEEDR |= 3u << shift;
            port->MODER = (port->MODER & ~(3u << shift)) | (2u << shift);
        }
    }
}

uint8_t lcd_init(void)
{
    // Called after SystemCoreClock, PWR and the 1 ms SysTick are initialized.
    // Temporarily allow backup-domain writes and restore the original access setting.
    uint32_t dbp = PWR->CR1 & PWR_CR1_DBP;
    PWR->CR1 |= PWR_CR1_DBP;
    uint8_t ok = wait_bits(&PWR->CR1, PWR_CR1_DBP, 10) && lcd_clock();
    if(!dbp)
    {
        PWR->CR1 &= ~PWR_CR1_DBP;
    }
    if(!ok)
    {
        return 0;
    }

    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN | RCC_AHB2ENR_GPIOBEN | RCC_AHB2ENR_GPIOCEN | RCC_AHB2ENR_GPIODEN;
    (void)RCC->AHB2ENR;
    lcd_pins(GPIOA, 0x87C0); // PA6-10, PA15
    lcd_pins(GPIOB, 0xF233); // PB0-1, PB4-5, PB9, PB12-15
    lcd_pins(GPIOC, 0x01F8); // PC3-8
    lcd_pins(GPIOD, 0xFF00); // PD8-15

    RCC->APB1ENR1 |= RCC_APB1ENR1_LCDEN;
    RCC->APB1RSTR1 |= RCC_APB1RSTR1_LCDRST;
    RCC->APB1RSTR1 &= ~RCC_APB1RSTR1_LCDRST;
    // Internal voltage, 1/4 duty, 1/3 bias, divider 31, contrast 5.
    LCD->CR = LCD_CR_DUTY_1 | LCD_CR_DUTY_0 | LCD_CR_BIAS_1;
    LCD->FCR = LCD_FCR_DIV | LCD_FCR_CC_2 | LCD_FCR_CC_0 | LCD_FCR_PON_2 | LCD_FCR_BLINKF_1;
    // Wait for the frame control settings to reach the LCD clock domain.
    if(!wait_bits(&LCD->SR, LCD_SR_FCRSR, 100))
    {
        return 0;
    }
    LCD->CR |= LCD_CR_LCDEN;
    available = wait_bits(&LCD->SR, LCD_SR_ENS | LCD_SR_RDY, 500);
    return available;
}

void lcd_show(LcdStatus status)
{
    // Never wait for a frame while the control loop is running.
    // Skip unchanged labels. If UDR is still set, the previous update is pending.
    // This call returns without queuing a new label.
    if(!available || (unsigned)status >= sizeof(labels) / sizeof(labels[0]) || previous == (int)status ||
       (LCD->SR & LCD_SR_UDR))
    {
        return;
    }
    // Start with all segments off so spaces and unsupported characters stay blank.
    // Four common lines (COM0..3) each use two 32-bit LCD RAM words.
    uint32_t frame[8] = {0};
    for(uint32_t pos = 0; pos < 6; pos++)
    {
        char ch = labels[status][pos];
        if(ch < 'A' || ch > 'Z')
        {
            continue;
        }
        // For example, 'B' selects letters[1] = 0x6714.
        uint16_t glyph = letters[ch - 'A'];
        for(uint32_t com = 0; com < 4; com++)
        {
            // Shift the current COM group into bits 0..3. Only these four bits are tested.
            uint32_t nibble = glyph >> (12u - 4u * com);
            for(uint32_t bit = 0; bit < 4; bit++)
            {
                if(nibble & (1u << bit))
                {
                    // Map the character position and bit to the SEG number.
                    // SEG / 32 selects the word within this COM pair. SEG % 32 selects its bit.
                    uint32_t seg = segments[pos][bit];
                    frame[2u * com + seg / 32u] |= 1u << (seg % 32u);
                }
            }
        }
    }
    // Copy the complete frame to LCD RAM before requesting a display update.
    for(uint32_t i = 0; i < 8; i++)
    {
        LCD->RAM[i] = frame[i];
    }
    // Clear the previous completion flag, then request a transfer to the display.
    LCD->CLR = LCD_CLR_UDDC;
    LCD->SR = LCD_SR_UDR;
    previous = (int)status;
}

void lcd_fault(uint8_t imu_error, uint8_t radio_error)
{
    // Both fault loops call this function every 500 ms.
    // With both faults present, show each label for two calls (about one second).
    static uint8_t phase;
    lcd_show(imu_error && (!radio_error || phase < 2) ? LCD_MPU_ERROR : LCD_RF_ERROR);
    phase = (phase + 1u) % 4u;
}

void lcd_update(uint8_t link, uint8_t armed, uint8_t outputs_enabled, uint8_t motor_command)
{
    // Show NO RC until the first valid link. A later disconnect shows LOST.
    static uint8_t linked_before;
    if(!link)
    {
        lcd_show(linked_before ? LCD_LOST : LCD_WAIT_RC);
        return;
    }
    linked_before = 1;
    // With a valid link, show READY when disarmed or TEST when armed with outputs off.
    if(!armed)
    {
        lcd_show(LCD_READY);
    }
    else if(!outputs_enabled)
    {
        lcd_show(LCD_TEST);
    }
    else
    {
        // FLY indicates an active motor command, not measured altitude.
        lcd_show(motor_command ? LCD_FLY : LCD_ARMED);
    }
}
