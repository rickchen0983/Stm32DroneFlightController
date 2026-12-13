#include "Mid_SBUS.h"

#if RECEIVER_TYPE == RX_FRSKY_SBUS
RcResult sbus_decode(RcDecoder *d, uint8_t byte)
{
    uint8_t *p = d->data;
    if(!d->used)
    {
        if(byte != 0x0F)
        {
            return RX_PENDING;
        }
    }
    p[d->used++] = byte;
    if(d->used < 2)
    {
        return RX_PENDING;
    }
    const uint8_t size = 25;
    if(d->used < size)
    {
        return RX_PENDING;
    }
    d->used = 0;
    if((p[24] != 0 && (p[24] & 0xCF) != 0x04) || (p[23] & 0xF0))
    {
        return RX_INVALID;
    }
    if(p[23] & 0x08)
    {
        return RX_FAILSAFE;
    }
    if(p[23] & 0x04)
    {
        return RX_INVALID; // Lost frame, ignore and keep the previous timestamp.
    }
    const uint8_t *payload = p + 1;
    const int32_t center = 992;
    for(uint8_t i = 0; i < 14; i++)
    {
        unsigned offset = 11u * i;
        const uint8_t *q = payload + offset / 8u;
        uint32_t packed = q[0] | (q[1] << 8) | (q[2] << 16);
        int32_t raw = (packed >> (offset % 8u)) & 0x7FFu;
        int32_t value = 1500 + (raw - center) * 5 / 8;
        d->channel[i] = (uint16_t)(value < 1000 ? 1000 : (value > 2000 ? 2000 : value));
    }
    return RX_CHANNELS;
}
#endif
