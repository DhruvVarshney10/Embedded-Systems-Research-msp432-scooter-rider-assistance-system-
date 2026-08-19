#include "util/crc.h"

/* Bitwise form: 8 shifts per byte costs ~1 us at 48 MHz for a 32-byte frame,
 * which is cheaper than carrying a 512-byte table in a 64 kB part. */
uint16_t crc16_ccitt_update(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)((uint16_t)byte << 8);
    for (uint8_t i = 0u; i < 8u; i++) {
        if ((crc & 0x8000u) != 0u) {
            crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
        } else {
            crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint16_t crc16_ccitt(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = CRC16_CCITT_INIT;
    for (size_t i = 0u; i < len; i++) {
        crc = crc16_ccitt_update(crc, p[i]);
    }
    return crc;
}
