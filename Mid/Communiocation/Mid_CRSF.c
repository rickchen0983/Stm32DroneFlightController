#include "Mid_CRSF.h"

#if RECEIVER_TYPE == RX_ELRS_CRSF
static uint8_t crsf_crc(const uint8_t *p, uint8_t count)
{
    uint8_t crc = 0;
    while(count--)
    {
        crc ^= *p++;
        for(uint8_t i = 0; i < 8; i++)
        {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0xD5u : 0u));
        }
    }
    return crc;
}

RcResult crsf_decode(RcDecoder *d, uint8_t byte)
{
    uint8_t *p = d->data;
    if(!d->used)
    {
        if(byte != 0xC8 && byte != 0x00)
        {
            return RX_PENDING;
        }
    }
    p[d->used++] = byte;
    if(d->used < 2)
    {
        return RX_PENDING;
    }
    if(p[1] < 2 || p[1] > sizeof(d->data) - 2)
    {
        d->used = 0;
        return RX_INVALID;
    }
    uint8_t size = p[1] + 2;
    if(d->used < size)
    {
        return RX_PENDING;
    }
    d->used = 0;
    if(crsf_crc(p + 2, size - 3) != p[size - 1])
    {
        return RX_INVALID;
    }
    if(p[2] == 0x14 && size == 14 && p[5] == 0)
    {
        return RX_FAILSAFE; // Uplink link quality is zero.
    }
    if(p[2] != 0x16 || size != 26)
    {
        return RX_PENDING; // Other frame types do not refresh the RC timeout.
    }
    const uint8_t *payload = p + 3;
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
