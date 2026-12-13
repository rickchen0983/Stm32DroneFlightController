#include "Mid_IBUS.h"

#if RECEIVER_TYPE == RX_FLYSKY_IBUS
RcResult ibus_decode(RcDecoder *d, uint8_t byte)
{
    uint8_t *p = d->data;
    if(!d->used)
    {
        if(byte != 0x20)
        {
            return RX_PENDING;
        }
    }
    p[d->used++] = byte;
    if(d->used < 2)
    {
        return RX_PENDING;
    }
    const uint8_t size = 32;
    if(d->used < size)
    {
        return RX_PENDING;
    }
    d->used = 0;
    uint16_t checksum = 0xFFFF;
    for(uint8_t i = 0; i < 30; i++)
    {
        checksum -= p[i];
    }
    if(p[1] != 0x40 || checksum != (uint16_t)(p[30] | (p[31] << 8)))
    {
        return RX_INVALID;
    }
    for(uint8_t i = 0; i < 14; i++)
    {
        int32_t value = p[2 + 2 * i] | (p[3 + 2 * i] << 8);
        if((i < 4 || i == RX_ARM_CH - 1) && (value < 800 || value > 2200))
        {
            return RX_INVALID;
        }
        d->channel[i] = (uint16_t)(value < 1000 ? 1000 : (value > 2000 ? 2000 : value));
    }
    return RX_CHANNELS;
}
#endif
