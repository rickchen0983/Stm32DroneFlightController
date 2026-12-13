#include "Driver_Motor_DShot.h"

#if MOTOR_IS_DSHOT
// Unidirectional DShot. Never send special commands 1 through 47.
uint16_t dshot_packet(int16_t command)
{
    uint32_t input = motor_limit(command);
    if(input == 0u)
    {
        return 0u;
    }

    // Map positive mixer commands 1..1000 onto the full throttle range 48..2047.
    uint32_t value = 48u + ((input - 1u) * 1999u + 499u) / 999u;
    uint32_t payload = value << 1; // No telemetry request.
    uint32_t checksum = (payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0Fu;
    return (uint16_t)((payload << 4) | checksum);
}

uint8_t dshot_encode(volatile DshotFrame *frame, const int16_t command[4], uint16_t throttle)
{
    uint8_t active = 0;
    for(unsigned motor = 0; motor < 4u; motor++)
    {
        uint16_t packet = 0;
        if(throttle > 1050u)
        {
            packet = dshot_packet(command[motor]);
        }
        if(packet != 0u)
        {
            active = 1;
        }

        for(unsigned bit = 0; bit < DSHOT_SLOTS; bit++)
        {
            uint32_t high = 0;
            if(bit < DSHOT_BITS)
            {
                if(packet & (0x8000u >> bit))
                {
                    high = DSHOT_ONE_TICKS;
                }
                else
                {
                    high = DSHOT_ZERO_TICKS;
                }
            }
            // Two all-low slots flush the compare preload after the final bit.
            if(motor < 3u)
            {
                frame->tim1[bit][motor] = high;
            }
            else
            {
                frame->tim2[bit] = high;
            }
        }
    }
    return active;
}
#endif
