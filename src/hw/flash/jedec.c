/* AMD, Fujitsu, ST M29W and Atmel x16 command cycles. The service
 * algorithms address words. CPU addresses and saved arrays use bytes. */
#include "hw/flash/jedec.h"
#include "hw/flash/internal.h"

enum Step {
    IDLE, UNLOCK_1, UNLOCK_2, PROGRAM_DATA, ERASE_SETUP, ERASE_1, ERASE_2
};

enum FlashOperation flash_jedec_command(FlashState *st, uint32_t addr,
                                        uint32_t value, int size) {
    /* A software reset is ignored during an embedded program or erase.
     * Only a physical reset can interrupt it. */
    if (st->busy) return FLASH_OP_NONE;
    unsigned step = st->jedec_step;
    st->jedec_step = IDLE;
    uint32_t off = addr - st->geo.base;
    if (off >= st->geo.size || (addr & 1u) || size != 2) return FLASH_OP_NONE;
    unsigned cmd = value & 0xffu;
    /* A program write consumes all sixteen data bits, even 00F0. */
    if (step == PROGRAM_DATA) {
        st->jedec_poll = (value ^ 0x80u) & 0x80u;
        st->mode = 4;
        return FLASH_OP_PROGRAM;
    }
    if (cmd == 0xf0u) {
        st->mode = st->sr = st->jedec_poll = 0;
        return FLASH_OP_NONE;
    }
    if (st->mode) return FLASH_OP_NONE; /* ID or latched failure */
    /* The early 16X4 and both 8192 revisions decode A14..A0.
     * Short decoders ignore A11 and higher, including the A21 connection. */
    int wide = st->geo.revision == NOR_REV_16X4 ||
               (st->geo.id_manufacturer == 0x1f &&
                (st->geo.id_device == 0xa0 || st->geo.id_device == 0xa3));
    uint32_t word = (off >> 1) & (wide ? 0x7fffu : 0x7ffu);
    int a = word == (wide ? 0x5555u : 0x555u);
    int b = word == (wide ? 0x2aaau : 0x2aau);
    switch (step) {
        case IDLE:
            if (a && cmd == 0xaau) st->jedec_step = UNLOCK_1;
            break;
        case UNLOCK_1:
            if (b && cmd == 0x55u) st->jedec_step = UNLOCK_2;
            break;
        case UNLOCK_2:
            if (!a) break;
            if (cmd == 0x90u) st->mode = 2;
            if (cmd == 0xa0u) st->jedec_step = PROGRAM_DATA;
            if (cmd == 0x80u) st->jedec_step = ERASE_SETUP;
            break;
        case ERASE_SETUP:
            if (a && cmd == 0xaau) st->jedec_step = ERASE_1;
            break;
        case ERASE_1:
            if (b && cmd == 0x55u) st->jedec_step = ERASE_2;
            break;
        case ERASE_2:
            if (cmd == 0x30u || (a && cmd == 0x10u)) {
                st->mode = 4;
                st->jedec_poll = 0; /* DQ7 low until erased */
                return cmd == 0x30u ? FLASH_OP_ERASE : FLASH_OP_CHIP_ERASE;
            }
            break;
    }
    return FLASH_OP_NONE;
}

uint16_t flash_jedec_status(const FlashState *st) {
    /* DQ5 persists with the complement of the expected DQ7 until F0.
     * Time advances independently of the number of reads. */
    return st->jedec_poll | (st->busy ? 0u : 0x20u);
}

uint32_t flash_jedec_read(FlashState *st, uint32_t addr, int size) {
    uint32_t word = flash_jedec_status(st);
    if (st->busy) st->jedec_poll ^= 0x40u;
    if (size >= 4) {
        uint32_t low = flash_jedec_status(st);
        if (st->busy) st->jedec_poll ^= 0x40u;
        return (word << 16) | low;
    }
    return size == 2 || (addr & 1u) ? word : 0;
}

/* AT49BV8192(T) command table note 5. The main and unlocked boot
 * blocks erase together. Its A revision erases four independent sectors.
 * A plain ID selects the service tool's independent-sector model. */
void flash_jedec_fill(FlashState *st, uint8_t *mem, uint32_t mask, uint8_t value) {
    const FlashGeometry *g = &st->geo;
    int chip = st->pending_kind == FLASH_OP_CHIP_ERASE;
    uint32_t end = g->base + g->size;
    uint32_t target = st->pending_addr;
    int coupled = g->revision == NOR_REV_8192 &&
                  (target == g->base || target + st->pending_size == end);
    for (uint32_t off = 0; off < g->size;) {
        FlashSector s;
        if (!flash_sector(g, g->base + off, &s)) return;
        if ((chip || s.start == target ||
             (coupled && (!off || s.start + s.size == end))) &&
            !(st->block_lock[s.index] & 1u)) {
            flash_array_fill(st, mem, mask, s.start, s.size, value);
        }
        off += s.size;
    }
}
