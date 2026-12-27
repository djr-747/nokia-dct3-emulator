#ifndef HW_FLASH_INTERNAL_H
#define HW_FLASH_INTERNAL_H

#include "hw/flash/flash.h"

enum {
    FLASH_SR_READY = 0x80, FLASH_SR_ERASE_SUSP = 0x40,
    FLASH_SR_ERASE = 0x20, FLASH_SR_PROG = 0x10, FLASH_SR_VPP = 0x08,
    FLASH_SR_PROG_SUSP = 0x04, FLASH_SR_LOCK = 0x02
};

void flash_pending(FlashState *st, unsigned kind, uint32_t addr,
                   uint32_t value, uint32_t size, uint64_t duration);

/* The settings partition is in CPU order. The memory mask belongs to
 * the backing store and must not change which partition an address hits. */
static inline int flash_in_eeprom(const FlashState *st, uint32_t addr) {
    const FlashGeometry *g = &st->geo;
    return g->eeprom_base && addr >= g->eeprom_base && addr - g->base < g->size;
}

void flash_array_fill(FlashState *st, uint8_t *mem, uint32_t mask,
                      uint32_t addr, uint32_t size, uint8_t value);
void flash_array_program(FlashState *st, uint8_t *mem, uint32_t mask,
                         uint32_t addr, uint16_t value, unsigned width);

/* The Sharp S3 command front end shares the NOR write state machine. */
int flash_s3_command(FlashState *st, uint32_t addr, uint32_t value, int size);
void flash_s3_program(FlashState *st, uint8_t *mem, uint32_t mask);
void flash_s3_finish(FlashState *st, unsigned operation);

#endif
