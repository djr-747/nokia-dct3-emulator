/* Resource addresses are offsets into the flash image only. No RAM,
 * CPU registers or host file paths cross this interface. */
#ifndef HW_DISPLAY_RTE2HJ_INTERNAL_H
#define HW_DISPLAY_RTE2HJ_INTERNAL_H

#include "hw/display/display.h"
#include <stdbool.h>
#include <stddef.h>

typedef struct {
    const uint8_t *data;
    uint32_t size, base;
} RteRom;

typedef struct {
    const uint8_t *data;
    unsigned width, height, top, baseline;
} RteBitmap;

bool rte_glyph(Rte2hjLcd *lcd, RteRom rom, unsigned style, unsigned code, RteBitmap *bitmap);
bool rte_icon(Rte2hjLcd *lcd, RteRom rom, unsigned id, RteBitmap *bitmap);

#endif
