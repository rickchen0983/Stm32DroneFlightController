// Host test for the real encoder. Compile with MOTOR_TYPE=MOTOR_DSHOT300 or MOTOR_DSHOT600.
#include <assert.h>
#include <limits.h>
#include "Driver_Motor_DShot.h"

static uint16_t read_packet(const DshotFrame *frame, unsigned channel)
{
    uint16_t packet = 0;
    for(unsigned i = 0; i < DSHOT_SLOTS; i++)
    {
        uint32_t ticks;
        if(channel == 3u)
        {
            ticks = frame->tim2[i];
        }
        else
        {
            ticks = frame->tim1[i][channel];
        }
        if(i >= DSHOT_BITS)
        {
            assert(ticks == 0u);
            continue;
        }
        assert(ticks == DSHOT_ONE_TICKS || ticks == DSHOT_ZERO_TICKS);
        packet = (uint16_t)((packet << 1) | (ticks == DSHOT_ONE_TICKS));
    }
    return packet;
}

int main(void)
{
#if MOTOR_TYPE == MOTOR_DSHOT300
    assert(DSHOT_TICKS == 240 && DSHOT_ZERO_TICKS == 90 && DSHOT_ONE_TICKS == 180);
#else
    assert(DSHOT_TICKS == 120 && DSHOT_ZERO_TICKS == 45 && DSHOT_ONE_TICKS == 90);
#endif
    assert(dshot_packet(0) == 0);
    assert(dshot_packet(1) == 0x0606);
    assert(dshot_packet(1000) == 0xFFEE);
    unsigned previous = 0;
    for(int32_t i = INT16_MIN; i <= INT16_MAX; i++)
    {
        uint16_t packet = dshot_packet((int16_t)i);
        unsigned value = packet >> 5;
        assert((packet & 0x10u) == 0u);
        assert(((packet ^ (packet >> 4) ^ (packet >> 8) ^ (packet >> 12)) & 15u) == 0);
        assert(value >= previous);
        if(i <= 0)
        {
            assert(value == 0u);
        }
        else if(i >= 1000)
        {
            assert(value == 2047u);
        }
        else
        {
            assert(value >= 48u && value > previous);
        }
        previous = value;
    }
    DshotFrame frame;
    int16_t commands[4] = {-1, 1, 500, 1000};
    assert(dshot_encode(&frame, commands, 1500));
    for(unsigned i = 0; i < 4; i++)
    {
        assert(read_packet(&frame, i) == dshot_packet(commands[i]));
    }
    assert(!dshot_encode(&frame, commands, 1050));
    for(unsigned i = 0; i < 4; i++)
    {
        assert(read_packet(&frame, i) == 0);
    }
    return 0;
}
