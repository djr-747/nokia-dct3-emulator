/* Optional stock boot test. Observe actual ARM requests at the MAD2 bus.
 * No firmware data, program values, OTP contents or arbitrary reads are logged.
 * Link wrapping keeps this single-process observer out of production builds. */
#include "machine/machine.h"
#include "services/identity_provision.h"
#include <stdio.h>
#include <stdlib.h>

uint32_t __real_mad2_read(void *, uint32_t, uint32_t, int, uint32_t);
void __real_mad2_write(void *, uint32_t, uint32_t, int, uint32_t);

static struct {
    unsigned ids[2], reads[2], polls, clear, program, erase, confirm, suspend, resume;
    unsigned user_words, locked_words, service_words, pr_writes;
} observed;

static void report(void) {
    fprintf(stderr, "NOR-BUS manufacturer=%04X device=%04X reads=%u/%u polls=%u "
                    "clear=%u setup=%u erase=%u confirm=%u suspend=%u resume=%u\n",
            observed.ids[0], observed.ids[1], observed.reads[0], observed.reads[1],
            observed.polls, observed.clear, observed.program, observed.erase,
            observed.confirm, observed.suspend, observed.resume);
    fprintf(stderr, "NOR-PR user=%X locked=%X service=%X writes=%u\n",
            observed.user_words, observed.locked_words, observed.service_words, observed.pr_writes);
}

uint32_t __wrap_mad2_read(void *p, uint32_t pc, uint32_t addr, int size, uint32_t ram) {
    uint32_t value = __real_mad2_read(p, pc, addr, size, ram);
    const FlashState *f = &((Dct3Machine *)p)->mad2.flash;
    uint32_t offset = addr - f->geo.base;
    if (offset >= f->geo.size) return value;
    if (f->mode == 1) observed.polls++;
    // Mask of user words seen in identifier mode. These are separate
    // from a read of the same addresses with the array selected.
    if (f->command_set == FLASH_COMMAND_SHARP_LRS13A1 && f->mode == 2 &&
        size == 2 && offset >= 0x10au && offset <= 0x110u && !(offset & 1u)) {
        unsigned bit = 1u << ((offset - 0x10au) / 2u);
        observed.user_words |= bit;
        if (!(f->geo.protection.bytes[1] & 2u)) observed.locked_words |= bit;
        if (identity_provision_state() == IDPROV_RUNNING) observed.service_words |= bit;
    }
    if (f->mode == 2 && size == 2 && (offset == 0 || offset == 2)) {
        observed.ids[offset / 2] = value;
        observed.reads[offset / 2]++;
    }
    return value;
}

void __wrap_mad2_write(void *p, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    static int active;
    if (!active) {
        if (atexit(report)) abort();
        active = 1;
    }
    const FlashState *f = &((Dct3Machine *)p)->mad2.flash;
    if (addr - f->geo.base < f->geo.size && f->pr_prog) observed.pr_writes++;
    if (addr - f->geo.base < f->geo.size && !f->prog && !f->pr_prog && !f->lock_setup) {
        switch (value & 0xffu) {
            case 0x50: observed.clear++; break;
            case 0x10: case 0x40: observed.program++; break;
            case 0x20: observed.erase++; break;
            case 0xb0: if (f->busy) observed.suspend++; break;
            case 0xd0:
                if (f->erase) observed.confirm++;
                else if (f->suspended) observed.resume++;
                break;
            default: break;
        }
    }
    __real_mad2_write(p, pc, addr, size, value);
}
