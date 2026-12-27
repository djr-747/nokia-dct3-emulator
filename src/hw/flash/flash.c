// x16 flash. The Intel-style and JEDEC command decoders share the array,
// guest-time deadlines, protection and physical reset behaviour.
//
// The firmware programs the EEPROM partition (settings/NVRAM bookkeeping) using
// the standard Intel CFI protocol exactly like MADos `hw/flash.c`:
//   clear-status 0x50 -> program-setup 0x40 (or erase 0x20 + confirm 0xD0) ->
//   write data -> poll the status register at the flash base until SR.7 (ready).
// Erase/program are bracketed by flash_vpp(1)/flash_vpp(0) (IO_UIF_CTRL3 0x33
// bit0). The persistent array is RAM-backed; WSM owns deferred mutations:
//   - program ANDs into the array (NOR flash only clears 1->0)
//   - a program/erase needs Vpp enabled, else it FAILS and sets the Vpp-low
//     status bit (SR.3) without modifying the array (matches real HW + MADos)
//   - guest-time deadlines control busy/ready; polling cannot complete work
//   - SR.3/4/5 error bits are 0 on success; clear-status (0x50) clears them
//   - read-id (0x90) returns the profile's declared JEDEC identity
// Flash region + the MCU+PPM/EEPROM split are per-model: flash spans
// [base, base+size) (2 MB on 3310/8850, 4 MB on 7110/3330), and the
// EEPROM/NVRAM partition starts at eeprom_base (shifts late on the larger images).

#include "hw/flash/internal.h"
#include "hw/flash/jedec.h"

#include <stddef.h>
#include <string.h>

#define SHARP_LOCK_CYCLES (56u * 13u)
#define SHARP_UNLOCK_CYCLES 13000000u
#define SHARP_CHIP_ERASE_CYCLES (42u * 13000000u)
/* LRS1360C section 5.1, LRS13A1 section 12.5. Both use NV locks,
 * but only the 13A1 provides an OTP area. */
static int sharp_lrs(const FlashState *st) {
    return st->command_set == FLASH_COMMAND_SHARP_LRS13A1 ||
           st->command_set == FLASH_COMMAND_SHARP_LRS1360C;
}

static int sharp_s3(const FlashState *st) {
    return st->command_set == FLASH_COMMAND_SHARP_LRS13071;
}

static int supports_cfi(const FlashState *st) {
    return st->command_set == FLASH_COMMAND_C3 || st->command_set == FLASH_COMMAND_ST ||
           sharp_s3(st);
}

static void flash_erase_result(FlashState *st, uint32_t addr, int invalid) {
    if (sharp_s3(st) && addr - st->geo.base < st->geo.size)
        st->s3.invalid[(addr - st->geo.base) >> 16] = (uint8_t)invalid;
}

static uint32_t sharp_resume_cycles(const FlashState *st) {
    return (st->command_set == FLASH_COMMAND_SHARP_LRS1360C ? 15000u : 600u) * 13u;
}

static uint32_t flash_identifier_word(const FlashState *st, uint32_t offset,
                                      uint32_t fallback);
static unsigned flash_block_index(const FlashState *st, uint32_t addr);
static void flash_sharp_fill(FlashState *st, uint8_t *mem, uint32_t mask, uint8_t value);

static uint8_t *flash_pr_location(FlashState *st, uint32_t offset) {
    return offset < 0x112u ? st->geo.protection.bytes + offset - 0x100u
                           : st->sharp_otp_tail + offset - 0x112u;
}

static int flash_pending_needs_array(const FlashState *st) {
    return st->pending_kind == FLASH_OP_PROGRAM || st->pending_kind == FLASH_OP_ERASE ||
           st->pending_kind == FLASH_OP_CHIP_ERASE || st->suspended_erase.valid;
}

static void flash_invalidate_pending(FlashState *st, uint8_t *mem, uint32_t mask) {
    if (st->pending_kind == FLASH_OP_ERASE) flash_erase_result(st, st->pending_addr, 1);
    if (st->command_set == FLASH_COMMAND_JEDEC &&
        (st->pending_kind == FLASH_OP_ERASE || st->pending_kind == FLASH_OP_CHIP_ERASE)) {
        flash_jedec_fill(st, mem, mask, 0);
        return;
    }
    switch (st->pending_kind) {
        case FLASH_OP_OTP:
            for (uint32_t i = 0; i < st->pending_size; ++i)
                *flash_pr_location(st, st->pending_addr - st->geo.base + i) = 0;
            break;
        case FLASH_OP_LOCK: st->block_lock[flash_block_index(st, st->pending_addr)] = 1; break;
        case FLASH_OP_UNLOCK_ALL: memset(st->block_lock, 1, sizeof st->block_lock); break;
        case FLASH_OP_PERMANENT_LOCK: st->sharp_permanent_lock = 1; break;
        case FLASH_OP_CHIP_ERASE: flash_sharp_fill(st, mem, mask, 0); break;
        default: flash_array_fill(st, mem, mask, st->pending_addr, st->pending_size, 0); break;
    }
}

static void flash_refresh_fetch(FlashState *st) {
    if (!st->mode && !st->reset_asserted) return; /* inactive view is never read */
    uint8_t *bytes = (uint8_t *)st->fetch_words;
    if (st->reset_asserted) {
        memset(bytes, 0xff, 4u); /* floating bus; the active mask is 3 */
        return;
    }
    if (st->mode == 1 || st->mode == 4 || st->mode == 5) {
        uint8_t sr = st->mode == 5 ? st->s3.xsr : st->mode == 4 ? flash_jedec_status(st) :
            st->busy ? st->sr & ~FLASH_SR_READY : st->sr | FLASH_SR_READY;
        bytes[0] = bytes[2] = 0; bytes[1] = bytes[3] = sr;
    } else if (st->mode >= 2) {
        for (uint32_t off = 0; off < sizeof st->fetch_words; off += 2u) {
            uint32_t word = st->mode == 3 ? flash_query_word(st, off)
                                        : flash_identifier_word(st, off, 0xffffu);
            bytes[off] = (uint8_t)(word >> 8); bytes[off + 1u] = (uint8_t)word;
        }
    }
}

const uint32_t* flash_fetch_words(const FlashState *st, uint32_t *mask) {
    if (!st->mode && !st->reset_asserted) return NULL;
    *mask = (st->mode == 2 || st->mode == 3) && !st->reset_asserted
        ? (uint32_t)sizeof st->fetch_words - 1u : 3u;
    return st->fetch_words;
}

/* Nominal 3 V times in 13 MHz cycles. Preserve per-fixture overrides.
 * Intel B3 290580-016 and C3 290645-014 section 4.7 supply the common
 * timing where a more specific part measurement is unavailable. */
static void flash_default_timings(FlashState *st) {
    FlashGeometry *g = &st->geo;
    uint32_t main_word = st->command_set == FLASH_COMMAND_C3 &&
                         g->id_device == 0x88ccu ? 12u * 13u : 22u * 13u;
    uint32_t small_word = main_word, main_erase = 13000000u, small_erase = 6500000u;
    uint32_t word_suspend = 65, erase_suspend = 65;
    if (sharp_s3(st)) { /* LRS13071 section 6.2.7, word mode */
        main_word = small_word = 288;
        main_erase = small_erase = 7280000;
        word_suspend = 94; erase_suspend = 202;
    } else if (sharp_lrs(st)) { /* LRS1360C and LRS13A1 section 12.5 */
        main_word = 33u * 13u; small_word = 36u * 13u;
        main_erase = 15600000u; small_erase = 7800000u;
        word_suspend = 6u * 13u; erase_suspend = 16u * 13u;
    } else if (g->id_manufacturer == 0x00b0u && st->command_set == FLASH_COMMAND_B3) {
        if (g->id_device == 0x4a || g->id_device == 0x60) {
            /* LH28F800BVE 6.2.8, LRS1319 and LRS1321 6.2.7. */
            main_word = 580; small_word = 597; /* 44.6 and 45.9 us */
            main_erase = 14820000u; small_erase = 4940000u;
            word_suspend = 91; erase_suspend = 234;
        } else if (g->id_device == 0x68) { /* LH28F160BG-TL 6.2.8 */
            main_word = 715; small_word = 780;
            main_erase = 15600000u; small_erase = 6500000u;
            word_suspend = 98; erase_suspend = 251;
        }
    }
    if (!g->param_program_cycles)
        g->param_program_cycles = g->program_cycles ? g->program_cycles : small_word;
    if (!g->program_cycles) g->program_cycles = main_word;
    if (!g->param_erase_cycles) g->param_erase_cycles = small_erase;
    if (!g->main_erase_cycles) g->main_erase_cycles = main_erase;
    if (!g->erase_suspend_cycles)
        g->erase_suspend_cycles = g->suspend_cycles ? g->suspend_cycles : erase_suspend;
    if (!g->suspend_cycles) g->suspend_cycles = word_suspend;
}

void flash_init(FlashState *st, const FlashGeometry *geo) {
    memset(st, 0, sizeof *st);
    st->geo = *geo;
    if (!st->geo.id_manufacturer) st->geo.id_manufacturer = DCT3_FLASH_MFR_INTEL;
    if (!st->geo.id_device) st->geo.id_device = dct3_flash_b3_top_device(geo->size);
    uint32_t id = ((uint32_t)st->geo.id_manufacturer << 16) | st->geo.id_device;
    enum Dct3NorFamily family = flash_geometry_family(&st->geo);
    /* Unbound B3 devices power up with WP# high. The board can drive it. */
    st->wp_high = 1;
    switch (family) {
        case NOR_B3: case NOR_SHARP: st->command_set = FLASH_COMMAND_B3; break;
        case NOR_C3: st->command_set = FLASH_COMMAND_C3; break;
        case NOR_ST: st->command_set = FLASH_COMMAND_ST; break;
        case NOR_I28F008: st->command_set = FLASH_COMMAND_INTEL_LEGACY; break;
        case NOR_AMD: case NOR_ATMEL: st->command_set = FLASH_COMMAND_JEDEC; break;
        default: st->command_set = FLASH_COMMAND_ARRAY; break;
    }
    if (family == NOR_C3) {
        st->wp_high = 0;
        memset(st->block_lock, 1, sizeof st->block_lock);
        if (!st->geo.protection.enabled) {
            st->geo.protection.enabled = 1;
            memset(st->geo.protection.bytes, 0xff, sizeof st->geo.protection.bytes);
            st->geo.protection.bytes[1] = 0xfe; /* factory area immutable */
        }
    }
    if (family == NOR_SHARP && id == 0x00b000eau) {
        st->command_set = FLASH_COMMAND_SHARP_LRS13A1;
        memset(st->sharp_otp_tail, 0xff, sizeof st->sharp_otp_tail);
        if (!st->geo.protection.enabled) {
            st->geo.protection.enabled = 1;
            memset(st->geo.protection.bytes, 0xff, sizeof st->geo.protection.bytes);
        }
    } else if (family == NOR_SHARP && id == 0x00b000e8u) {
        st->command_set = FLASH_COMMAND_SHARP_LRS1360C;
        st->geo.protection.enabled = 0;
    } else if (family == NOR_SHARP && id == 0x00b000d0u) {
        st->command_set = FLASH_COMMAND_SHARP_LRS13071;
        st->geo.protection.enabled = 0;
    }
    flash_default_timings(st);
    st->vpp = 1;   // unbound compatibility supply; the board owns pin binding
}

void flash_pending(FlashState *st, unsigned kind, uint32_t addr,
                   uint32_t value, uint32_t size, uint64_t duration) {
    if (st->pending_kind == 2u && st->suspended) {
        st->suspended_erase.addr = st->pending_addr;
        st->suspended_erase.size = st->pending_size;
        st->suspended_erase.remaining_cycles = st->remaining_cycles;
        st->suspended_erase.valid = 1;
    }
    st->pending_kind = (uint8_t)kind;
    st->pending_addr = addr;
    st->pending_value = value;
    st->pending_size = size;
    st->deadline = UINT64_MAX - st->cycle < duration
        ? UINT64_MAX : st->cycle + duration;
    st->completion_cycle = st->deadline;
    st->suspend_cycle = st->remaining_cycles = 0;
    st->erase_resume_deadline = 0;
    st->suspended = 0;
    st->busy = 1;
}

static void flash_advance(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                      uint64_t cycle) {
    if (cycle < st->cycle) return; /* lifecycle owners must rebase explicitly */
    st->cycle = cycle;
    if (!st->deadline || cycle < st->deadline) return;
    /* A coarse owner advance must still acknowledge at the requested time,
     * before the original completion, rather than completing suspended work. */
    if (st->suspend_cycle && st->suspend_cycle < st->completion_cycle) {
        st->remaining_cycles = st->completion_cycle - st->suspend_cycle;
        st->suspended = 1;
        st->busy = 0;
        st->deadline = st->completion_cycle = st->suspend_cycle = 0;
        st->erase_resume_deadline = 0;
        st->sr |= st->pending_kind == 2u ? FLASH_SR_ERASE_SUSP : FLASH_SR_PROG_SUSP;
        return;
    }
    if (flash_pending_needs_array(st) && !mem) return; /* wait for owner rebind */
    uint64_t completed = st->deadline;
    unsigned operation = st->pending_kind;
    if (!st->vpp) {
        /* Intel B3 table 7: Vpp is checked again before verification.
         * Failed contents are unspecified; choose the same deterministic
         * invalid-location result as RP# interruption, not atomic rollback. */
        unsigned erase = st->pending_kind == FLASH_OP_ERASE ||
            st->pending_kind == FLASH_OP_UNLOCK_ALL || st->pending_kind == FLASH_OP_CHIP_ERASE;
        st->sr |= FLASH_SR_VPP | (erase ? FLASH_SR_ERASE : FLASH_SR_PROG);
        flash_invalidate_pending(st, mem, mem_mask);
        st->interrupted_operations++;
        if (st->suspended_erase.valid) {
            flash_erase_result(st, st->suspended_erase.addr, 1);
            flash_array_fill(st, mem, mem_mask, st->suspended_erase.addr,
                             st->suspended_erase.size, 0);
            st->interrupted_operations++;
            memset(&st->suspended_erase, 0, sizeof st->suspended_erase);
        }
    } else if (st->pending_kind == 3u) {
        for (uint32_t i = 0; i < st->pending_size; ++i)
            *flash_pr_location(st, st->pending_addr - st->geo.base + i) &=
                (uint8_t)(st->pending_value >> (8u * (st->pending_size - 1u - i)));
    } else if (st->pending_kind == FLASH_OP_LOCK) {
        st->block_lock[flash_block_index(st, st->pending_addr)] = 1;
    } else if (st->pending_kind == FLASH_OP_UNLOCK_ALL) {
        memset(st->block_lock, 0, sizeof st->block_lock);
    } else if (st->pending_kind == FLASH_OP_PERMANENT_LOCK) {
        st->sharp_permanent_lock = 1;
    } else if (st->command_set == FLASH_COMMAND_JEDEC &&
               (st->pending_kind == FLASH_OP_ERASE || st->pending_kind == FLASH_OP_CHIP_ERASE)) {
        flash_jedec_fill(st, mem, mem_mask, 0xff);
    } else if (st->pending_kind == FLASH_OP_CHIP_ERASE) {
        flash_sharp_fill(st, mem, mem_mask, 0xff);
    } else if (mem && st->pending_kind == FLASH_OP_ERASE) {
        flash_erase_result(st, st->pending_addr, 0);
        flash_array_fill(st, mem, mem_mask, st->pending_addr, st->pending_size, 0xff);
    } else if (mem && st->pending_kind == FLASH_OP_PROGRAM) {
        if (sharp_s3(st) && st->s3.active.count)
            flash_s3_program(st, mem, mem_mask);
        else
            flash_array_program(st, mem, mem_mask, st->pending_addr,
                                (uint16_t)st->pending_value, st->pending_size);
    }
    if (st->command_set == FLASH_COMMAND_JEDEC && !st->sr) {
        st->mode = 0;
        st->jedec_poll = 0;
    }
    st->busy = 0;
    st->deadline = 0;
    st->pending_kind = 0;
    st->completion_cycle = st->suspend_cycle = st->remaining_cycles = 0;
    st->erase_resume_deadline = 0;
    st->suspended = 0;
    st->sr &= (uint8_t)~(FLASH_SR_ERASE_SUSP | FLASH_SR_PROG_SUSP);
    if (st->suspended_erase.valid) {
        st->pending_kind = 2;
        st->pending_addr = st->suspended_erase.addr;
        st->pending_size = st->suspended_erase.size;
        st->remaining_cycles = st->suspended_erase.remaining_cycles;
        st->suspended = 1;
        st->sr |= FLASH_SR_ERASE_SUSP;
        memset(&st->suspended_erase, 0, sizeof st->suspended_erase);
    }
    if (sharp_s3(st)) {
        /* A queued buffer begins at the previous completion edge even
         * if the owner did not access the NOR between the two writes. */
        st->cycle = completed;
        flash_s3_finish(st, operation);
        st->cycle = cycle;
    }
}

void flash_advance_to(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                      uint64_t cycle) {
    flash_advance(st, mem, mem_mask, cycle);
    if (sharp_s3(st) && st->busy && st->deadline <= cycle && mem)
        flash_advance(st, mem, mem_mask, cycle);
    flash_refresh_fetch(st);
}

void flash_set_vpp(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                    uint64_t cycle, int enabled) {
    flash_advance_to(st, mem, mem_mask, cycle);
    st->vpp = enabled != 0;
}

int flash_rebase_time(FlashState *st, uint64_t cycle) {
    uint64_t old = st->cycle;
    if (st->erase_resume_deadline <= old) st->erase_resume_deadline = 0;
    uint64_t *times[] = { &st->deadline, &st->completion_cycle, &st->suspend_cycle,
                         &st->erase_resume_deadline };
    for (unsigned i = 0; i < sizeof times / sizeof times[0]; ++i)
        if (*times[i] && *times[i] <= old) return -1;
    for (unsigned i = 0; i < sizeof times / sizeof times[0]; ++i) {
        if (!*times[i]) continue;
        uint64_t remaining = *times[i] - old;
        *times[i] = UINT64_MAX - cycle < remaining ? UINT64_MAX : cycle + remaining;
    }
    st->cycle = cycle;
    return 0;
}

/* Observers compare generations. Only an actual change to a settings
 * byte counts, including the deterministic outcome of an interrupted
 * operation. Keep zero reserved for a boot with no changes. */
static void settings_changed(FlashState *st) {
    if (++st->eeprom_generation == 0) st->eeprom_generation = 1;
}

void flash_array_fill(FlashState *st, uint8_t *mem, uint32_t mask,
                      uint32_t addr, uint32_t size, uint8_t value) {
    int changed = 0;
    for (uint32_t i = 0; i < size; ++i) {
        uint8_t *byte = &mem[(addr + i) & mask];
        if (*byte != value && flash_in_eeprom(st, addr + i)) changed = 1;
        *byte = value;
    }
    if (changed) settings_changed(st);
}

void flash_array_program(FlashState *st, uint8_t *mem, uint32_t mask,
                         uint32_t addr, uint16_t value, unsigned width) {
    if (width != 1 && width != 2) return;
    int changed = 0;
    for (unsigned i = 0; i < width; ++i) {
        uint8_t *byte = &mem[(addr + i) & mask];
        uint8_t next = *byte & (value >> (8u * (width - 1u - i)));
        if (*byte != next && flash_in_eeprom(st, addr + i)) changed = 1;
        *byte = next;
    }
    if (changed) settings_changed(st);
}

int flash_set_reset(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                     uint64_t cycle, int asserted) {
    flash_advance_to(st, mem, mem_mask, cycle);
    if (!asserted) { st->reset_asserted = 0; flash_refresh_fetch(st); return 0; }
    if (!mem && flash_pending_needs_array(st)) return -1;
    /* Intel B3 3.1.4: an aborted word/block is no longer valid. Zero fill
     * is one deterministic allowed result, not an analogue pulse model or
     * a guarantee that real interrupted devices return these same bits. */
    if (st->pending_kind) {
        flash_invalidate_pending(st, mem, mem_mask);
        st->interrupted_operations++;
    }
    if (st->suspended_erase.valid) {
        flash_erase_result(st, st->suspended_erase.addr, 1);
        flash_array_fill(st, mem, mem_mask, st->suspended_erase.addr,
                         st->suspended_erase.size, 0);
        st->interrupted_operations++;
    }
    memset(&st->suspended_erase, 0, sizeof st->suspended_erase);
    st->mode = st->prog = st->pr_prog = st->erase = st->sr = 0;
    st->jedec_step = st->jedec_poll = 0;
    st->busy = st->suspended = st->pending_kind = 0;
    st->deadline = st->completion_cycle = st->suspend_cycle = st->remaining_cycles = 0;
    st->erase_resume_deadline = 0;
    st->reset_asserted = 1;
    st->lock_setup = 0;
    if (sharp_s3(st)) memset(&st->s3, 0, offsetof(FlashSharpS3, invalid));
    if (st->command_set == FLASH_COMMAND_C3)
        memset(st->block_lock, 1, sizeof st->block_lock);
    flash_refresh_fetch(st);
    return 0;
}

static unsigned flash_block_index(const FlashState *st, uint32_t addr) {
    FlashSector sector;
    return flash_sector(&st->geo, addr, &sector) ? sector.index : FLASH_MAX_BLOCKS;
}

static uint8_t flash_lock_status(const FlashState *st, unsigned index) {
    if (index >= FLASH_MAX_BLOCKS) return 1u;
    uint8_t status = st->block_lock[index];
    if ((status & 2u) && !st->wp_high) status |= 1u;
    return status;
}

static int flash_sharp_block_locked(const FlashState *st, uint32_t addr, int wp_high) {
    FlashSector sector;
    if (!flash_sector(&st->geo, addr, &sector)) return 1;
    if (sharp_s3(st)) return !wp_high && st->block_lock[sector.index];
    return (st->block_lock[sector.index] & 1u) || (!wp_high && sector.wp);
}

static void flash_sharp_fill(FlashState *st, uint8_t *mem, uint32_t mask, uint8_t value) {
    for (uint32_t off = 0; off < st->geo.size;) {
        uint32_t addr = st->geo.base + off;
        FlashSector sector;
        if (!flash_sector(&st->geo, addr, &sector)) return;
        uint32_t size = sector.size;
        if (!flash_sharp_block_locked(st, addr, st->pending_value != 0)) {
            flash_erase_result(st, addr, !value);
            flash_array_fill(st, mem, mask, addr, size, value);
        }
        off += size;
    }
}

static int flash_block_locked(const FlashState *st, const FlashSector *sector) {
    if (st->command_set == FLASH_COMMAND_JEDEC)
        return st->block_lock[sector->index] & 1u;
    if (st->command_set == FLASH_COMMAND_C3)
        return flash_lock_status(st, sector->index) & 1u;
    if (sharp_s3(st)) return !st->wp_high && st->block_lock[sector->index];
    if (sharp_lrs(st))
        return (st->block_lock[sector->index] & 1u) || (!st->wp_high && sector->wp);
    return st->command_set == FLASH_COMMAND_B3 && !st->wp_high && sector->wp;
}

static uint32_t flash_identifier_word(const FlashState *st, uint32_t offset,
                                      uint32_t fallback) {
    if (sharp_s3(st) && (offset & 0xffffu) == 4u) return flash_query_word(st, offset);
    if ((st->command_set == FLASH_COMMAND_C3 || sharp_lrs(st) ||
         st->command_set == FLASH_COMMAND_JEDEC) &&
        offset < st->geo.size && (offset & 0xfffu) == 4u) {
        FlashSector sector;
        uint32_t addr = st->geo.base + offset;
        if (flash_sector(&st->geo, addr, &sector) && addr - sector.start == 4u)
            return st->command_set == FLASH_COMMAND_C3 ? flash_lock_status(st, sector.index)
                                                       : st->block_lock[sector.index] & 1u;
    }
    if (sharp_lrs(st) && offset == 6u) return st->sharp_permanent_lock;
    if (st->command_set == FLASH_COMMAND_SHARP_LRS13A1) {
        if (offset >= 0x112u && offset < 0x2000u) {
            unsigned i = offset - 0x112u;
            return ((unsigned)st->sharp_otp_tail[i] << 8) | st->sharp_otp_tail[i + 1u];
        }
    }
    return dct3_flash_id_read(2, offset, 2, fallback,
        st->geo.id_manufacturer, st->geo.id_device, &st->geo.protection);
}

void flash_set_wp(FlashState *st, int high) {
    st->wp_high = high != 0;
    flash_refresh_fetch(st);
}

static void flash_lock_confirm(FlashState *st, uint32_t addr, unsigned command) {
    unsigned index = flash_block_index(st, addr);
    st->lock_setup = 0;
    st->mode = 1;
    if (sharp_lrs(st) || sharp_s3(st)) {
        unsigned kind = command == 0x01u ? FLASH_OP_LOCK :
                        command == 0xd0u ? FLASH_OP_UNLOCK_ALL : FLASH_OP_PERMANENT_LOCK;
        unsigned error = kind == FLASH_OP_UNLOCK_ALL ? FLASH_SR_ERASE : FLASH_SR_PROG;
        if (index >= FLASH_MAX_BLOCKS ||
            (command != 0x01u && command != 0xd0u && (sharp_s3(st) || command != 0xf1u)))
            st->sr |= FLASH_SR_ERASE | FLASH_SR_PROG;
        else if (!st->vpp) st->sr |= FLASH_SR_VPP | error;
        else if ((sharp_s3(st) && !st->wp_high) || (st->sharp_permanent_lock && command != 0xf1u))
            st->sr |= FLASH_SR_LOCK | error;
        else if (sharp_s3(st)) flash_pending(st, kind, addr, 0, 0,
                            kind == FLASH_OP_UNLOCK_ALL ? 7280000u : 288u);
        else flash_pending(st, kind, addr, 0, 0,
                            kind == FLASH_OP_UNLOCK_ALL ? SHARP_UNLOCK_CYCLES : SHARP_LOCK_CYCLES);
        return;
    }
    if (index >= FLASH_MAX_BLOCKS ||
        (command != 0x01u && command != 0xd0u && command != 0x2fu)) {
        st->sr |= FLASH_SR_PROG | FLASH_SR_ERASE;
        return;
    }
    /* Intel C3 290645-014 4.3: lock changes are instantaneous and legal
     * during erase suspend. They do not resume or cancel that operation. */
    if ((st->block_lock[index] & 2u) && !st->wp_high) return;
    if (command == 0x01u) st->block_lock[index] |= 1u;
    else if (command == 0xd0u) st->block_lock[index] &= (uint8_t)~1u;
    else st->block_lock[index] = 3u;
}

static void flash_program(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                          uint32_t addr, uint32_t value, int size) {
    if (!flash_in_eeprom(st, addr)) st->codewrite = addr;
    st->last_cmd_addr = addr;
    // Vpp must be on to program, exactly as MADos brackets flash_write_ram with
    // flash_vpp(1). With Vpp off the write state machine sets SR.3 and the array
    // is unchanged (real-HW behaviour). The firmware enables Vpp around its own
    // record-store writes, so the success path is unaffected.
    if (!st->vpp) { st->sr |= FLASH_SR_VPP | FLASH_SR_PROG; st->busy = 0; return; }
    FlashSector sector;
    unsigned width = size >= 2 ? 2u : 1u;
    if (!flash_sector(&st->geo, addr, &sector) ||
        (width == 2u && (addr & 1u)) || sector.size - (addr - sector.start) < width) {
        st->sr |= FLASH_SR_PROG;
        return;
    }
    if (flash_block_locked(st, &sector)) {
        st->sr |= FLASH_SR_PROG | FLASH_SR_LOCK;
        return;
    }
    if (!mem) return;
    if (st->suspended && st->pending_kind == 2u &&
        addr >= st->pending_addr && addr - st->pending_addr < st->pending_size) {
        st->sr |= FLASH_SR_PROG;
        return; /* the suspended erase block is unavailable for programming */
    }
    if (st->command_set == FLASH_COMMAND_JEDEC) {
        uint32_t word = ((uint32_t)mem[addr & mem_mask] << 8) | mem[(addr + 1u) & mem_mask];
        if ((word & value) != (value & 0xffffu)) st->sr |= FLASH_SR_PROG;
    }
    flash_pending(st, FLASH_OP_PROGRAM, addr, value, width,
                  sector.parameter ? st->geo.param_program_cycles : st->geo.program_cycles);
    st->programs++;
    if (flash_in_eeprom(st, addr)) st->eeprom_programs++;
}

static void flash_erase_block(FlashState *st, uint8_t *mem, uint32_t mem_mask, uint32_t addr) {
    if (!flash_in_eeprom(st, addr)) st->codewrite = addr;
    st->last_cmd_addr = addr;
    if (!st->vpp) { st->sr |= FLASH_SR_VPP | FLASH_SR_ERASE; st->busy = 0; return; }
    FlashSector sector;
    if (!flash_sector(&st->geo, addr, &sector)) { st->sr |= FLASH_SR_ERASE; return; }
    if (flash_block_locked(st, &sector)) {
        st->sr |= FLASH_SR_ERASE | FLASH_SR_LOCK;
        return;
    }
    if (!mem) return;
    (void)mem_mask;
    flash_pending(st, FLASH_OP_ERASE, sector.start, 0u, sector.size,
                  sector.parameter ? st->geo.param_erase_cycles : st->geo.main_erase_cycles);
    st->erases++;
}

static void flash_erase_chip(FlashState *st) {
    if (!st->vpp) { st->sr |= FLASH_SR_VPP | FLASH_SR_ERASE; return; }
    if (!st->geo.size) { st->sr |= FLASH_SR_ERASE; return; }
    /* LRS13A1 5.4 skips software-locked and WP#-protected boot blocks.
     * JEDEC bulk erase uses a nominal main-block time per 64 KiB. */
    uint64_t cycles = st->command_set == FLASH_COMMAND_JEDEC ?
        (uint64_t)st->geo.main_erase_cycles * (st->geo.size >> 16) : SHARP_CHIP_ERASE_CYCLES;
    if (sharp_s3(st)) cycles = 232700000u;
    flash_pending(st, FLASH_OP_CHIP_ERASE, st->geo.base, st->wp_high,
                  st->geo.size, cycles);
    st->erases++;
    st->codewrite = st->geo.base;
}

// C3-compatible C0h Protection Program sequence: the setup write is followed
// by one address+data write. PR bytes are independent of the RAM-backed array;
// 0->1 transitions are impossible (OTP). C3 specifies SR.4 on an invalid PR
// address and SR.1|SR.4 for a write to a locked segment.
static void flash_pr_program(FlashState *st, uint32_t addr, uint32_t value, int size) {
    st->last_cmd_addr = addr;
    if (!st->vpp) {
        st->sr |= FLASH_SR_VPP | FLASH_SR_PROG;
        st->busy = 0;
        return;
    }
    if (!st->geo.protection.enabled || addr < st->geo.base) {
        st->sr |= FLASH_SR_PROG;
        return;
    }
    uint32_t off = addr - st->geo.base;
    int sharp = st->command_set == FLASH_COMMAND_SHARP_LRS13A1;
    uint32_t last = sharp ? 0x1fffu : 0x111u;
    if (size <= 0 || off < 0x100u || off > last ||
        (uint32_t)size - 1u > last - off ||
        (size >= 2 && (size != 2 || (off & 1u)))) {
        st->sr |= FLASH_SR_PROG;
        return;
    }
    // Factory bytes are manufacturer-programmed and immutable. The user segment
    // is locked by PR-LOCK bit 1 == 0; the profile's FFFDh witness prelocks it.
    int lock_word = (off >= 0x100u && off <= 0x101u);
    int factory_word = (off >= 0x102u && off <= 0x109u);
    int user_word = off >= 0x10Au;
    uint16_t lock = ((uint16_t)st->geo.protection.bytes[0] << 8) |
                    st->geo.protection.bytes[1];
    if ((factory_word && (!sharp || !(lock & 1u))) ||
        (user_word && !(lock & 0x0002u)) ||
        (lock_word && !sharp && !(lock & 0x0002u))) {
        st->sr |= FLASH_SR_PROG | FLASH_SR_LOCK;
        return;
    }

    flash_pending(st, 3u, addr, value, (uint32_t)size, st->geo.program_cycles);
    st->programs++;
}

// Returns the value to deliver for a flash read; ram_value is the array data.
uint32_t flash_read(FlashState *st, const uint8_t *mem, uint32_t mem_mask,
                    uint32_t addr, int size, uint32_t ram_value) {
    (void)mem; (void)mem_mask;
    /* RP# disables the outputs. All-ones is the virtual bus's floating-read
     * convention, not a claim that the chip drives a value while reset. */
    if (st->reset_asserted) return size >= 4 ? UINT32_MAX : size >= 2 ? 0xffffu : 0xffu;
    if (st->mode == 4) return flash_jedec_read(st, addr, size);
    // Intel B3 section 3.2.3: status is selected for the whole device. In
    // x16 mode DQ15..8 are zero. ARM word reads comprise two x16 transfers;
    // byte reads select the corresponding lane in the big-endian word.
    if (st->mode == 1 || st->mode == 5) {
        uint32_t sr = st->mode == 5 ? st->s3.xsr :
            st->busy ? st->sr & ~FLASH_SR_READY : st->sr | FLASH_SR_READY;
        if (size >= 4) return (sr << 16) | sr;
        return size >= 2 || (addr & 1u) ? sr : 0;
    }
    // Intel autoselect / read-ID (mode 2). After a 0x90 command the device returns
    // its manufacturer ID at word offset 0, device ID at offset 2, and block-lock/ext at
    // offset 4 (array data elsewhere), until a 0xFF/0xF0 read-array reset. The 3410's
    // flash-chip detector (FLASH_DRIVER_INSTALL 0x3F1304) writes 0x90 to the flash base,
    // REQUIRES the readback to change, then matches mfr/dev against its ID table
    // (0x4C2960, FLASH_ID_LOOKUP 0x3F12B0). Without a real ID the match fails and it
    // installs a NO-OP program/erase driver (stub 0x3F1301 -> [0x12E738]). The
    // default selects an Intel B3 part at the mapped capacity; this is not
    // evidence every physical board used that part. Instruction fetches use
    // flash_fetch_words() and follow the same selected chip mode.
    // read-id (mode 2) -> JEDEC IDs from the shared model; any other mode -> array data.
    // Legacy unit fixtures can initialize MAD2 without machine_init(), leaving
    // geometry base zero. Preserve their shared Intel ID behavior; real model
    // profiles always provide the mapped flash base and use full byte offsets.
    uint32_t offset = st->geo.base || st->geo.size
        ? addr - st->geo.base : (addr & 0x7u);
    if (st->mode >= 2) {
        uint32_t hi = st->mode == 3 ? flash_query_word(st, offset & ~1u)
                                  : flash_identifier_word(st, offset & ~1u, 0xffffu);
        if (size >= 4)
            return (hi << 16) | (st->mode == 3 ? flash_query_word(st, offset + 2u)
                                  : flash_identifier_word(st, offset + 2u, 0xffffu));
        if (size >= 2) return hi;
        return offset & 1u ? hi & 0xffu : hi >> 8;
    }
    return ram_value;
}

uint32_t flash_read_at(FlashState *st, uint8_t *mem, uint32_t mask, uint64_t cycle,
                       uint32_t addr, int size) {
    /* A JEDEC device switches directly from polling to the programmed
     * word. A value prefetched by the CPU before this edge can still
     * contain the old DQ7 and DQ5 bits and falsely signal failure. */
    flash_advance_to(st, mem, mask, cycle);
    uint32_t array = 0;
    if (!st->mode && mem)
        for (int i = 0; i < size; ++i)
            array = (array << 8) | mem[(addr + i) & mask];
    return flash_read(st, mem, mask, addr, size, array);
}

// Handles a write to the flash region (command or program data).
static void flash_command(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                 uint32_t addr, uint32_t value, int size) {
    st->cmds++;                      // DIAG: any write to the flash region
    if (st->reset_asserted) return;
    if (st->command_set == FLASH_COMMAND_JEDEC) {
        switch (flash_jedec_command(st, addr, value, size)) {
            case FLASH_OP_PROGRAM: flash_program(st, mem, mem_mask, addr, value, size); break;
            case FLASH_OP_ERASE: flash_erase_block(st, mem, mem_mask, addr); break;
            case FLASH_OP_CHIP_ERASE: flash_erase_chip(st); break;
            default: break;
        }
        return;
    }
    if (st->command_set == FLASH_COMMAND_ARRAY) {
        /* Identity only. There is no known mutating command sequence. */
        if ((value & 0xffu) == 0x90u) st->mode = 2;
        if ((value & 0xffu) == 0xffu || (value & 0xffu) == 0xf0u) st->mode = 0;
        return;
    }
    if (sharp_s3(st) && !st->prog && !st->erase && !st->lock_setup &&
        flash_s3_command(st, addr, value, size)) return;
    /* Intel B3 sections 3.2.4/3.2.5: only status and suspend commands alter a
     * running WSM. Suspend has its own latency, independent of polling. */
    if (st->busy) {
        if ((value & 0xffu) == 0x70u) st->mode = 1;
        if ((value & 0xffu) == 0xb0u && !st->suspend_cycle &&
            (st->pending_kind == FLASH_OP_PROGRAM || st->pending_kind == FLASH_OP_ERASE)) {
            uint32_t latency = st->pending_kind == 2u
                ? st->geo.erase_suspend_cycles : st->geo.suspend_cycles;
            st->suspend_cycle = UINT64_MAX - st->cycle < latency
                ? UINT64_MAX : st->cycle + latency;
            if (st->erase_resume_deadline && st->suspend_cycle < st->erase_resume_deadline &&
                st->suspend_cycle < st->completion_cycle) {
                /* Short repeated resume intervals on LRS devices do
                 * not provide the nominal erase duration. This digital
                 * model discards the uncommitted interval on early suspend;
                 * it does not infer the part's analogue erase-pulse timing. */
                uint64_t lost = st->suspend_cycle -
                    (st->erase_resume_deadline - sharp_resume_cycles(st));
                st->completion_cycle = UINT64_MAX - st->completion_cycle < lost
                    ? UINT64_MAX : st->completion_cycle + lost;
            }
            st->erase_resume_deadline = 0;
            if (st->suspend_cycle < st->deadline) st->deadline = st->suspend_cycle;
            st->mode = 1;
        }
        return;
    }
    if (st->lock_setup) {
        flash_lock_confirm(st, addr, value & 0xffu);
        return;
    }
    if (st->suspended && !st->prog && !st->pr_prog) {
        switch (value & 0xffu) {
            case 0x70: st->mode = 1; break;
            case 0xff: case 0xf0: st->mode = 0; break;
            case 0x90: st->mode = 2; break;
            case 0x98:
                if (supports_cfi(st)) st->mode = 3;
                break;
            case 0x50:
                st->sr &= (uint8_t)~(FLASH_SR_PROG | FLASH_SR_ERASE | FLASH_SR_LOCK | FLASH_SR_VPP);
                break;
            case 0x60:
                if (st->command_set == FLASH_COMMAND_C3 && st->pending_kind == 2u)
                    st->lock_setup = 1;
                break;
            case 0xd0:
                st->completion_cycle = UINT64_MAX - st->cycle < st->remaining_cycles
                    ? UINT64_MAX : st->cycle + st->remaining_cycles;
                st->deadline = st->completion_cycle;
                if (sharp_lrs(st) && st->pending_kind == FLASH_OP_ERASE) {
                    uint32_t interval = sharp_resume_cycles(st);
                    st->erase_resume_deadline = UINT64_MAX - st->cycle < interval
                        ? UINT64_MAX : st->cycle + interval;
                }
                st->remaining_cycles = 0;
                st->suspended = 0;
                st->busy = 1;
                st->sr &= (uint8_t)~(FLASH_SR_ERASE_SUSP | FLASH_SR_PROG_SUSP);
                if (st->suspended_erase.valid) st->sr |= FLASH_SR_ERASE_SUSP;
                st->mode = 1;
                break;
            case 0x40: case 0x10:
                if (st->pending_kind == 2u) { st->prog = 1; st->mode = 1; }
                break;
            default: break;
        }
        return;
    }
    if (st->pr_prog) {               // C0 protection setup consumes the next write
        flash_pr_program(st, addr, value, size);
        st->pr_prog = 0;
        st->mode = 1;
        return;
    }
    if (st->prog) {                  // previous command was program-setup: this is data
        flash_program(st, mem, mem_mask, addr, value, size);
        st->prog = 0;
        st->mode = 1;                // enter read-status
        return;
    }
    if (st->erase) {
        int chip = st->erase == 2;
        st->erase = 0;
        st->mode = 1;
        if ((value & 0xffu) == 0xd0u) {
            if (chip) flash_erase_chip(st);
            else flash_erase_block(st, mem, mem_mask, addr);
        }
        else
            st->sr |= FLASH_SR_PROG | FLASH_SR_ERASE;
        return;
    }
    st->last_cmd_addr = addr;
    switch (value & 0xFF) {
        case 0xFF: case 0xF0: st->mode = 0; st->erase = 0; break;  // read-array
        case 0x40: case 0x10: st->prog = 1; st->mode = 1; break;   // program setup
        case 0x20:            st->erase = 1; st->mode = 1; break;  // erase setup
        case 0x30:            if (sharp_lrs(st) || sharp_s3(st)) {
                                  st->erase = 2; st->mode = 1;
                              }
                              break;
        case 0xD0:            st->mode = 1; break;                       // no operation awaiting resume
        case 0x70:            st->mode = 1; break;                       // read-status
        case 0x50:            st->sr = 0; st->busy = 0; break;      // clear status register
        case 0x90:            st->mode = 2; break;                       // read-id / autoselect (mfr+device ID)
        case 0x98:            if (supports_cfi(st)) st->mode = 3;
                              break;
        case 0xC0:            if (st->geo.protection.enabled) {
                                  st->pr_prog = 1; st->mode = 1;
                              }
                              break;                                      // C3 protection-program setup
        case 0x60:            if (st->command_set == FLASH_COMMAND_C3 || sharp_lrs(st) || sharp_s3(st)) {
                                  st->lock_setup = 1; st->mode = 1;
                              }
                              break;
        default:              break;                                          // ignore unknown
    }
}

void flash_write(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                  uint32_t addr, uint32_t value, int size) {
    flash_command(st, mem, mem_mask, addr, value, size);
    flash_refresh_fetch(st);
}
