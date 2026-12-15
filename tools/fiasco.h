/* WinTesla 0B record. The address and byte count are both big-endian.
 * Bytes 4 and 8 hold the payload and header checksums. */
#ifndef DCT3_FIASCO_H
#define DCT3_FIASCO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

enum { FIASCO_HEADER_SIZE = 9 };

static inline uint32_t fiasco_be24(const uint8_t *p)
{
    return ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2];
}

/* Check record bounds before using the payload. */
static inline bool fiasco_block(const uint8_t *p, size_t available,
                                uint32_t *addr, uint32_t *length)
{
    if (available < FIASCO_HEADER_SIZE || p[0] != 0x0b)
        return false;
    *addr = fiasco_be24(p + 1);
    *length = fiasco_be24(p + 5);
    return *length <= available - FIASCO_HEADER_SIZE && *length <= 0x1000000u - *addr;
}

typedef struct FiascoSpan {
    uint32_t lo, hi;
    size_t offset, blocks;
} FiascoSpan;

/* Load self-addressed records in a 24-bit address space. A fresh MCU
 * leaves holes erased. Overlays must leave all other bytes intact. */
static inline bool fiasco_load(uint8_t *memory, size_t size, uint32_t flash_base,
                               const uint8_t *data, size_t bytes, bool fresh,
                               FiascoSpan *span)
{
    *span = (FiascoSpan){ .lo = UINT32_MAX, .hi = flash_base };
    while (span->offset < bytes && data[span->offset] == 0x0b) {
        const uint8_t *record = data + span->offset;
        uint32_t addr, len;
        if (!fiasco_block(record, bytes - span->offset, &addr, &len) ||
            addr < flash_base || addr + len > size)
            return false;
        if (fresh && addr > span->hi)
            memset(memory + span->hi, 0xff, addr - span->hi);
        memcpy(memory + addr, record + FIASCO_HEADER_SIZE, len);
        if (addr < span->lo) span->lo = addr;
        if (addr + len > span->hi) span->hi = addr + len;
        span->offset += FIASCO_HEADER_SIZE + len;
        span->blocks++;
    }
    return span->blocks != 0;
}

#endif
