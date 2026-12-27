/* Private interface. Array mutation and the guest clock belong to flash.c. */
#ifndef DCT3_HW_FLASH_JEDEC_H
#define DCT3_HW_FLASH_JEDEC_H

#include "hw/flash/flash.h"

enum FlashOperation flash_jedec_command(FlashState *st, uint32_t addr,
                                        uint32_t value, int size);
uint16_t flash_jedec_status(const FlashState *st);
uint32_t flash_jedec_read(FlashState *st, uint32_t addr, int size);
void flash_jedec_fill(FlashState *st, uint8_t *mem, uint32_t mask, uint8_t value);

#endif
