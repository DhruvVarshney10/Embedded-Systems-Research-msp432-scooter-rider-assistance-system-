/**
 * @file    crc.h
 * @brief   CRC-16/CCITT-FALSE over telemetry and black-box records.
 */
#ifndef RAS_CRC_H
#define RAS_CRC_H

#include <stddef.h>
#include <stdint.h>

#define CRC16_CCITT_INIT 0xFFFFu

uint16_t crc16_ccitt_update(uint16_t crc, uint8_t byte);
uint16_t crc16_ccitt(const void *data, size_t len);

#endif /* RAS_CRC_H */
