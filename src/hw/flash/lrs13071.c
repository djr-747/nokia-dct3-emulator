/* Sharp LRS13071, sections 4.9 and 4.14. The 16-bit bus can fill
 * the next buffer while the write state machine commits the first. */
#include "hw/flash/internal.h"

enum { IDLE, COUNT, DATA, CONFIRM, STS_CONFIG };

static void start_buffer(FlashState *st) {
    FlashSharpS3 *s3 = &st->s3;
    FlashWordBuffer *b = &s3->input;
    FlashSector sector;
    s3->queued = 0;
    if (!st->vpp) {
        st->sr |= FLASH_SR_VPP | FLASH_SR_PROG;
        return;
    }
    if (!flash_sector(&st->geo, b->addr, &sector) ||
        (st->suspended && sector.start == st->pending_addr)) {
        st->sr |= FLASH_SR_PROG;
        return;
    }
    if (!st->wp_high && st->block_lock[sector.index]) {
        st->sr |= FLASH_SR_PROG | FLASH_SR_LOCK;
        return;
    }
    s3->active = *b;
    /* Section 4.9 specifies a partial write up to the erase boundary.
     * Keep the requested count until completion to report the error. */
    uint32_t bytes = sector.size - (b->addr - sector.start);
    if (bytes > 2u * b->count) bytes = 2u * b->count;
    /* Section 6.2.7, 5.76 us per byte at nominal 3 V and 13 MHz. */
    flash_pending(st, FLASH_OP_PROGRAM, b->addr, 0, bytes, (7488u * bytes + 50u) / 100u);
    st->last_cmd_addr = b->addr;
    st->programs += bytes / 2u;
    if (!flash_in_eeprom(st, b->addr)) st->codewrite = b->addr;
    for (uint32_t i = 0; i < bytes; i += 2)
        st->eeprom_programs += flash_in_eeprom(st, b->addr + i);
}

int flash_s3_command(FlashState *st, uint32_t addr, uint32_t value, int size) {
    FlashSharpS3 *s3 = &st->s3;
    FlashWordBuffer *b = &s3->input;
    unsigned cmd = value & 0xffu;
    switch (s3->phase) {
    case IDLE:
        if (cmd == 0xb8 && !st->busy && !st->suspended) {
            s3->phase = STS_CONFIG;
            return 1;
        }
        if (cmd != 0xe8) return 0;
        /* XSR.7 is sampled at E8, not updated by subsequent reads. */
        st->mode = 5;
        s3->xsr = 0;
        if (s3->queued || (st->sr & (FLASH_SR_ERASE | FLASH_SR_PROG)) ||
            (st->busy && !s3->active.count) || st->suspend_cycle ||
            (st->suspended && st->pending_kind != FLASH_OP_ERASE)) return 1;
        if (size != 2 || (addr & 1u) || addr - st->geo.base >= st->geo.size) break;
        s3->xsr = FLASH_SR_READY;
        s3->phase = COUNT;
        b->addr = addr;
        return 1;
    case STS_CONFIG:
        if (cmd > 3) break;
        s3->sts = (uint8_t)cmd;
        s3->phase = IDLE;
        return 1;
    case COUNT:
        if (addr != b->addr || size != 2 || cmd >= 16) break;
        b->count = (uint8_t)(cmd + 1);
        s3->loaded = 0;
        s3->phase = DATA;
        st->mode = 1;
        return 1;
    case DATA: {
        unsigned i = (addr - b->addr) / 2u;
        if (size != 2 || (addr & 1u) || i >= b->count || (i && !s3->loaded) ||
            (s3->loaded & (1u << i))) break;
        b->words[i] = (uint16_t)value;
        s3->loaded |= (uint16_t)(1u << i);
        if (s3->loaded == (1u << b->count) - 1u) s3->phase = CONFIRM;
        return 1;
    }
    case CONFIRM:
        if (cmd != 0xd0) break;
        s3->phase = IDLE;
        if (st->busy) s3->queued = 1;
        else start_buffer(st);
        return 1;
    }
    st->mode = 1;
    st->sr |= FLASH_SR_PROG | FLASH_SR_ERASE;
    s3->phase = IDLE;
    return 1;
}

void flash_s3_program(FlashState *st, uint8_t *mem, uint32_t mask) {
    const FlashWordBuffer *b = &st->s3.active;
    for (unsigned i = 0; i < st->pending_size; i += 2)
        flash_array_program(st, mem, mask, b->addr + i, b->words[i / 2], 2);
    if (st->pending_size < 2u * b->count) st->sr |= FLASH_SR_PROG | FLASH_SR_ERASE;
}

void flash_s3_finish(FlashState *st, unsigned operation) {
    FlashSharpS3 *s3 = &st->s3;
    unsigned pulse = operation == FLASH_OP_PROGRAM || operation == FLASH_OP_LOCK ? 2 : 1;
    if (s3->sts & pulse) ++s3->sts_pulses;
    s3->active.count = 0;
    if (st->sr & (FLASH_SR_PROG | FLASH_SR_ERASE)) {
        s3->phase = IDLE;
        s3->queued = s3->xsr = 0;
        st->mode = 1;
    } else if (s3->queued) {
        start_buffer(st);
    }
}
