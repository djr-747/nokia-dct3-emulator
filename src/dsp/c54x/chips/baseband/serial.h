#ifndef DCT3_MAD2_SERIAL_H
#define DCT3_MAD2_SERIAL_H

#include <stdbool.h>
#include <stdint.h>

/* C54x serial word transfers (SPRU131G sections 9.2 and 9.3).
 * The handset supplies the frame sync and routes the interrupt. */
enum {
    MAD2_SP0 = 0x20, MAD2_SP1 = 0x30,
    MAD2_DRR = 0, MAD2_DXR, MAD2_SPC, MAD2_BSPCE,
    MAD2_DLB = 2, MAD2_FO = 4, MAD2_FE = 0x80,
    MAD2_XRST = 0x40, MAD2_RRST = 0x80,
    MAD2_RRDY = 0x400, MAD2_XRDY = 0x800,
    MAD2_XSREMPTY = 0x1000, MAD2_RSRFULL = 0x2000
};

typedef struct {
    uint16_t rx, tx, control, extension, status;
} Mad2Serial;

static inline bool mad2_serial_address(uint16_t address)
{
    unsigned base = address & ~3u;
    return base == MAD2_SP0 || base == MAD2_SP1;
}

static inline bool mad2_serial_byte(const Mad2Serial *sp)
{
    return (sp->control & MAD2_FO) && !(sp->extension & MAD2_FE);
}

/* The BSP discards the newly arrived word on overrun. The unread
 * DRR remains available until the processor acknowledges it. */
static inline bool mad2_serial_frame(Mad2Serial *sp, uint16_t input)
{
    if (sp->control & MAD2_XRST) {
        if (sp->status & MAD2_XRDY)
            sp->status &= ~MAD2_XSREMPTY;
        else
            sp->status |= MAD2_XRDY | MAD2_XSREMPTY;
    }
    if (!(sp->control & MAD2_RRST))
        return false;
    if (sp->status & MAD2_RRDY) {
        sp->status |= MAD2_RSRFULL;
        return false;
    }
    if (sp->control & MAD2_DLB)
        input = sp->tx;
    sp->rx = mad2_serial_byte(sp) ? (uint8_t)input : input;
    sp->status |= MAD2_RRDY;
    return true;
}

static inline uint16_t mad2_serial_read(Mad2Serial *sp, unsigned reg)
{
    switch (reg) {
    case MAD2_DRR:
        sp->status &= ~(MAD2_RRDY | MAD2_RSRFULL);
        return sp->rx;
    case MAD2_DXR: return sp->tx;
    case MAD2_SPC: return sp->control | sp->status;
    default: return sp->extension;
    }
}

static inline void mad2_serial_write(Mad2Serial *sp, unsigned reg, uint16_t value)
{
    switch (reg) {
    case MAD2_DRR: sp->rx = value; break;
    case MAD2_DXR:
        sp->tx = value;
        if (sp->control & MAD2_XRST)
            sp->status &= ~MAD2_XRDY;
        break;
    case MAD2_SPC:
        sp->control = value & 0xc0feu;
        if (!(value & MAD2_RRST))
            sp->status &= ~(MAD2_RRDY | MAD2_RSRFULL);
        if (!(value & MAD2_XRST))
            sp->status = (sp->status & ~MAD2_XSREMPTY) | MAD2_XRDY;
        break;
    default: sp->extension = value; break;
    }
}

#endif
