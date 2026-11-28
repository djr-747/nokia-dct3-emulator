// Flash chip (Intel/Sharp CFI command set), refactor Phase 10: opaque
// FlashState; geometry cached at init; RAM passed per access.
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

#include "hw/flash/flash.h"
#include "core/dct3_flash_id.h"   // shared Intel/Sharp CFI read-ID model (single source)

#include <string.h>

#define FLASH_BLOCK  0x00010000u     // 64 KB erase block (ASIC-generic)
#define FLASH_SR_READY  0x80u        // SR.7 = write state machine ready
#define FLASH_SR_ERASE  0x20u        // SR.5 = erase error
#define FLASH_SR_PROG   0x10u        // SR.4 = program error
#define FLASH_SR_VPP    0x08u        // SR.3 = Vpp low / programming voltage error
#define FLASH_SR_LOCK   0x02u        // C3 SR.1 = protection-register lock error
#define FLASH_SR_PROG_SUSP  0x04u
#define FLASH_SR_ERASE_SUSP 0x40u
#define SHARP_LOCK_CYCLES (56u * 13u)
#define SHARP_UNLOCK_CYCLES 13000000u
#define SHARP_CHIP_ERASE_CYCLES (42u * 13000000u)
#define SHARP_RESUME_CYCLES (600u * 13u)

static uint32_t flash_identifier_word(const FlashState *st, uint32_t offset,
                                      uint32_t fallback);
static uint32_t flash_query_word(const FlashState *st, uint32_t offset);
static void flash_invalidate_array(uint8_t *mem, uint32_t mask,
                                    uint32_t addr, uint32_t size);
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
    switch (st->pending_kind) {
        case FLASH_OP_OTP:
            for (uint32_t i = 0; i < st->pending_size; ++i)
                *flash_pr_location(st, st->pending_addr - st->geo.base + i) = 0;
            break;
        case FLASH_OP_LOCK: st->block_lock[flash_block_index(st, st->pending_addr)] = 1; break;
        case FLASH_OP_UNLOCK_ALL: memset(st->block_lock, 1, sizeof st->block_lock); break;
        case FLASH_OP_PERMANENT_LOCK: st->sharp_permanent_lock = 1; break;
        case FLASH_OP_CHIP_ERASE: flash_sharp_fill(st, mem, mask, 0); break;
        default: flash_invalidate_array(mem, mask, st->pending_addr, st->pending_size); break;
    }
}

static void flash_refresh_fetch(FlashState *st) {
    if (!st->mode && !st->reset_asserted) return; /* inactive view is never read */
    uint8_t *bytes = (uint8_t *)st->fetch_words;
    if (st->reset_asserted) {
        memset(bytes, 0xff, 4u); /* floating bus; the active mask is 3 */
        return;
    }
    if (st->mode == 1) {
        uint8_t sr = st->busy ? st->sr & ~FLASH_SR_READY : st->sr | FLASH_SR_READY;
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
    *mask = st->mode >= 2 && !st->reset_asserted
        ? (uint32_t)sizeof st->fetch_words - 1u : 3u;
    return st->fetch_words;
}

void flash_init(FlashState *st, const FlashGeometry *geo) {
    memset(st, 0, sizeof *st);
    st->geo = *geo;
    if (!st->geo.id_manufacturer) st->geo.id_manufacturer = DCT3_FLASH_MFR_INTEL;
    if (!st->geo.id_device) st->geo.id_device = dct3_flash_b3_top_device(geo->size);
    st->command_set = FLASH_COMMAND_B3;
    /* Unbound B3 compatibility board supplies WP# high, preserving its
     * writable top parameter blocks. A board pin binding overrides this
     * physical input through flash_set_wp(); it is not a software unlock. */
    st->wp_high = 1;
    if (st->geo.id_manufacturer == 0x0089u &&
        (st->geo.id_device == 0x88c0u || st->geo.id_device == 0x88c2u ||
         st->geo.id_device == 0x88c4u || st->geo.id_device == 0x88ccu)) {
        st->command_set = FLASH_COMMAND_C3;
        st->wp_high = 0;
        memset(st->block_lock, 1, sizeof st->block_lock);
        if (!st->geo.protection.enabled) {
            st->geo.protection.enabled = 1;
            memset(st->geo.protection.bytes, 0xff, sizeof st->geo.protection.bytes);
            st->geo.protection.bytes[1] = 0xfe; /* factory area immutable */
        }
    }
    /* Intel 290580-016 / 290645-014 section 4.7 (0.25um B3/C3), or Sharp LRS13A1
     * 2003-01-24 section 12.5. Select by chip ID, never handset name.
     * This is timing selection; the full part/geometry catalog is separate. */
    int sharp = st->geo.id_manufacturer == 0x00b0u && st->geo.id_device == 0x00eau;
    if (sharp) {
        st->command_set = FLASH_COMMAND_SHARP_LRS13A1;
        memset(st->sharp_otp_tail, 0xff, sizeof st->sharp_otp_tail);
        if (!st->geo.protection.enabled) {
            st->geo.protection.enabled = 1;
            memset(st->geo.protection.bytes, 0xff, sizeof st->geo.protection.bytes);
        }
    }
    /* 64-Mbit C3 exists only on the newer process. Other C3 defaults select
     * the documented 0.25um nominal model, matching the B3 word duration. */
    unsigned word_us = st->command_set == FLASH_COMMAND_C3 &&
                       st->geo.id_device == 0x88ccu ? 12u : 22u;
    if (!st->geo.param_program_cycles)
        st->geo.param_program_cycles = st->geo.program_cycles ? st->geo.program_cycles : (sharp ? 36u : word_us) * 13u;
    if (!st->geo.program_cycles) st->geo.program_cycles = (sharp ? 33u : word_us) * 13u;
    if (!st->geo.param_erase_cycles) st->geo.param_erase_cycles = sharp ? 7800000u : 6500000u;
    if (!st->geo.main_erase_cycles) st->geo.main_erase_cycles = sharp ? 15600000u : 13000000u;
    if (!st->geo.erase_suspend_cycles)
        st->geo.erase_suspend_cycles = st->geo.suspend_cycles ? st->geo.suspend_cycles : (sharp ? 16u : 5u) * 13u;
    if (!st->geo.suspend_cycles) st->geo.suspend_cycles = (sharp ? 6u : 5u) * 13u;
    st->mode = 0;
    st->prog = 0;
    st->pr_prog = 0;
    st->erase = 0;
    st->sr = 0;
    st->busy = 0;
    st->vpp = 1;   // unbound compatibility supply; the board owns pin binding
    st->programs = 0;
    st->erases = 0;
    st->codewrite = 0;
    st->cmds = 0;
    st->eeprom_programs = 0;
    st->last_cmd_addr = 0;
}

static void flash_pending(FlashState *st, unsigned kind, uint32_t addr,
                           uint32_t value, uint32_t size, uint32_t duration) {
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
    uint32_t addr = st->pending_addr & mem_mask;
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
            flash_invalidate_array(mem, mem_mask, st->suspended_erase.addr,
                                   st->suspended_erase.size);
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
    } else if (st->pending_kind == FLASH_OP_CHIP_ERASE) {
        flash_sharp_fill(st, mem, mem_mask, 0xff);
    } else if (mem && st->pending_kind == 2u) {
        for (uint32_t i = 0; i < st->pending_size; ++i)
            mem[(addr + i) & mem_mask] = 0xff;
    } else if (mem && st->pending_kind == 1u) {
        if (st->pending_size >= 2u) {
            mem[addr] &= (uint8_t)(st->pending_value >> 8);
            mem[(addr + 1u) & mem_mask] &= (uint8_t)st->pending_value;
        } else mem[addr] &= (uint8_t)st->pending_value;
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
}

void flash_advance_to(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                      uint64_t cycle) {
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

static void flash_invalidate_array(uint8_t *mem, uint32_t mask,
                                    uint32_t addr, uint32_t size) {
    for (uint32_t i = 0; i < size; ++i) mem[(addr + i) & mask] = 0;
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
        flash_invalidate_array(mem, mem_mask, st->suspended_erase.addr,
                               st->suspended_erase.size);
        st->interrupted_operations++;
    }
    memset(&st->suspended_erase, 0, sizeof st->suspended_erase);
    st->mode = st->prog = st->pr_prog = st->erase = st->sr = 0;
    st->busy = st->suspended = st->pending_kind = 0;
    st->deadline = st->completion_cycle = st->suspend_cycle = st->remaining_cycles = 0;
    st->erase_resume_deadline = 0;
    st->reset_asserted = 1;
    st->lock_setup = 0;
    if (st->command_set == FLASH_COMMAND_C3)
        memset(st->block_lock, 1, sizeof st->block_lock);
    flash_refresh_fetch(st);
    return 0;
}

// Erase-block size for an address. DCT3 MAD2 parts are top-boot Intel flash: the
// top 64 KB of the device is 8x 8 KB PARAMETER blocks (where the FFS/PMM records
// rotate), the rest is 64 KB main blocks. A profile may OVERRIDE the region via
// geo.param_base/param_block; otherwise the generic default (top 64 KB / 8 KB)
// applies to any device with a known flash size. Erasing one param block must NOT
// spill into its 8 KB-spaced neighbours — else the FFS's active block gets wiped and
// the next boot's validate fails → CONTACT SERVICE.
static uint32_t flash_erase_blk(const FlashState *st, uint32_t addr) {
    uint32_t pbase = st->geo.param_base;
    uint32_t psize = st->geo.param_block;
    if (!pbase) {                                   // generic top-boot default
        if (!st->geo.size) return FLASH_BLOCK;      // unknown geometry: uniform
        pbase = st->geo.base + st->geo.size - FLASH_BLOCK;
        psize = 0x2000u;                            // 8 KB parameter blocks
    } else if (!psize) {
        psize = 0x2000u;
    }
    return (addr >= pbase) ? psize : FLASH_BLOCK;
}

static unsigned flash_block_index(const FlashState *st, uint32_t addr) {
    if (!st->geo.size || addr < st->geo.base ||
        addr - st->geo.base >= st->geo.size) return FLASH_MAX_BLOCKS;
    uint32_t off = addr - st->geo.base;
    uint32_t param = st->geo.param_base ? st->geo.param_base - st->geo.base
                                      : st->geo.size - FLASH_BLOCK;
    uint32_t size = st->geo.param_block ? st->geo.param_block : 0x2000u;
    unsigned index = off < param ? off / FLASH_BLOCK
                                : param / FLASH_BLOCK + (off - param) / size;
    return index < FLASH_MAX_BLOCKS ? index : FLASH_MAX_BLOCKS;
}

static uint8_t flash_lock_status(const FlashState *st, unsigned index) {
    if (index >= FLASH_MAX_BLOCKS) return 1u;
    uint8_t status = st->block_lock[index];
    if ((status & 2u) && !st->wp_high) status |= 1u;
    return status;
}

static int flash_sharp_block_locked(const FlashState *st, uint32_t addr, int wp_high) {
    unsigned index = flash_block_index(st, addr);
    if (index >= FLASH_MAX_BLOCKS || (st->block_lock[index] & 1u)) return 1;
    return !wp_high && addr - st->geo.base >= st->geo.size - 0x4000u;
}

static void flash_sharp_fill(FlashState *st, uint8_t *mem, uint32_t mask, uint8_t value) {
    for (uint32_t off = 0; off < st->geo.size;) {
        uint32_t addr = st->geo.base + off, size = flash_erase_blk(st, addr);
        if (!flash_sharp_block_locked(st, addr, st->pending_value != 0))
            for (uint32_t i = 0; i < size; ++i) mem[(addr + i) & mask] = value;
        off += size;
    }
}

static int flash_block_locked(const FlashState *st, uint32_t addr) {
    if (st->command_set == FLASH_COMMAND_C3)
        return flash_lock_status(st, flash_block_index(st, addr)) & 1u;
    if (st->command_set == FLASH_COMMAND_SHARP_LRS13A1)
        return flash_sharp_block_locked(st, addr, st->wp_high);
    /* Intel B3 290580-016 3.3/table 8: WP# protects only the two
     * uppermost parameter blocks on the selected top-boot parts. */
    if (st->command_set == FLASH_COMMAND_B3 && !st->wp_high && st->geo.size) {
        uint32_t size = st->geo.param_block ? st->geo.param_block : 0x2000u;
        uint32_t off = addr - st->geo.base;
        return off < st->geo.size && off >= st->geo.size - 2u * size;
    }
    return 0;
}

static uint32_t flash_identifier_word(const FlashState *st, uint32_t offset,
                                      uint32_t fallback) {
    if (st->command_set == FLASH_COMMAND_C3 && offset < st->geo.size &&
        offset % flash_erase_blk(st, st->geo.base + offset) == 4u)
        return flash_lock_status(st, flash_block_index(st, st->geo.base + offset));
    if (st->command_set == FLASH_COMMAND_SHARP_LRS13A1) {
        if (offset == 6u) return st->sharp_permanent_lock;
        if (offset < st->geo.size && offset % flash_erase_blk(st, st->geo.base + offset) == 4u)
            return st->block_lock[flash_block_index(st, st->geo.base + offset)] & 1u;
        if (offset >= 0x112u && offset < 0x2000u) {
            unsigned i = offset - 0x112u;
            return ((unsigned)st->sharp_otp_tail[i] << 8) | st->sharp_otp_tail[i + 1u];
        }
    }
    return dct3_flash_id_read(2, offset, 2, fallback,
        st->geo.id_manufacturer, st->geo.id_device, &st->geo.protection);
}

static uint32_t flash_query_word(const FlashState *st, uint32_t offset) {
    /* Intel C3 290645-014 appendix C, tables 18..22. x16 query data uses
     * DQ7..0, at word-addressed offsets. Undefined words return ones. */
    static const uint8_t cfi[0x48] = {
        [0x10] = 'Q', 'R', 'Y', 3, 0, 0x35,
        [0x1b] = 0x27, 0x36, 0xb4, 0xc6, 5, 0, 0x0a, 0, 4, 0, 3,
        [0x28] = 1,
        [0x2c] = 2,
        [0x30] = 1, 7, 0, 0x20,
        [0x35] = 'P', 'R', 'I', '1', '0', 0x66,
        [0x3e] = 1, 3, 0, 0x33, 0xc0, 1, 0x80, 0, 3, 3
    };
    unsigned word = offset / 2u;
    if (st->command_set != FLASH_COMMAND_C3 || word < 0x10u || word >= sizeof cfi)
        return 0xffffu;
    unsigned exponent = st->geo.id_device == 0x88c0u ? 20u :
                        st->geo.id_device == 0x88c2u ? 21u :
                        st->geo.id_device == 0x88c4u ? 22u : 23u;
    if (word == 0x27u) return exponent;
    if (word == 0x2du) return (1u << (exponent - 16u)) - 2u;
    return cfi[word];
}

void flash_set_wp(FlashState *st, int high) {
    st->wp_high = high != 0;
    flash_refresh_fetch(st);
}

static void flash_lock_confirm(FlashState *st, uint32_t addr, unsigned command) {
    unsigned index = flash_block_index(st, addr);
    st->lock_setup = 0;
    st->mode = 1;
    if (st->command_set == FLASH_COMMAND_SHARP_LRS13A1) {
        unsigned kind = command == 0x01u ? FLASH_OP_LOCK :
                        command == 0xd0u ? FLASH_OP_UNLOCK_ALL : FLASH_OP_PERMANENT_LOCK;
        unsigned error = kind == FLASH_OP_UNLOCK_ALL ? FLASH_SR_ERASE : FLASH_SR_PROG;
        if (index >= FLASH_MAX_BLOCKS ||
            (command != 0x01u && command != 0xd0u && command != 0xf1u))
            st->sr |= FLASH_SR_ERASE | FLASH_SR_PROG;
        else if (!st->vpp) st->sr |= FLASH_SR_VPP | error;
        else if (st->sharp_permanent_lock && command != 0xf1u)
            st->sr |= FLASH_SR_LOCK | error;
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
    if (addr < st->geo.eeprom_base) st->codewrite = addr;   // DIAG only: program below eeprom_base (non-EEPROM region; legit for a custom FFS)
    st->last_cmd_addr = addr;
    // Vpp must be on to program, exactly as MADos brackets flash_write_ram with
    // flash_vpp(1). With Vpp off the write state machine sets SR.3 and the array
    // is unchanged (real-HW behaviour). The firmware enables Vpp around its own
    // record-store writes, so the success path is unaffected.
    if (!st->vpp) { st->sr |= FLASH_SR_VPP | FLASH_SR_PROG; st->busy = 0; return; }
    if (flash_block_locked(st, addr)) {
        st->sr |= FLASH_SR_PROG | FLASH_SR_LOCK;
        return;
    }
    if (!mem) return;
    if (st->suspended && st->pending_kind == 2u &&
        addr >= st->pending_addr && addr - st->pending_addr < st->pending_size) {
        st->sr |= FLASH_SR_PROG;
        return; /* the suspended erase block is unavailable for programming */
    }
    (void)mem_mask;
    flash_pending(st, 1u, addr, value, size >= 2 ? 2u : 1u,
                  flash_erase_blk(st, addr) < FLASH_BLOCK
                  ? st->geo.param_program_cycles : st->geo.program_cycles);
    st->programs++;
    if (addr >= st->geo.eeprom_base) st->eeprom_programs++;   // DIAG: EEPROM-partition write
}

static void flash_erase_block(FlashState *st, uint8_t *mem, uint32_t mem_mask, uint32_t addr) {
    if (addr < st->geo.eeprom_base) st->codewrite = addr;   // DIAG only (see flash_program) — recorded, NOT blocked
    st->last_cmd_addr = addr;
    if (!st->vpp) { st->sr |= FLASH_SR_VPP | FLASH_SR_ERASE; st->busy = 0; return; }
    if (flash_block_locked(st, addr)) {
        st->sr |= FLASH_SR_ERASE | FLASH_SR_LOCK;
        return;
    }
    if (mem) {
        uint32_t blk  = flash_erase_blk(st, addr);   // boot-block geometry (see helper)
        uint32_t base = (addr & ~(blk - 1)) & mem_mask;
        flash_pending(st, 2u, base, 0u, blk, blk < FLASH_BLOCK
                      ? st->geo.param_erase_cycles : st->geo.main_erase_cycles);
    }
    st->erases++;
}

static void flash_erase_chip(FlashState *st) {
    if (!st->vpp) { st->sr |= FLASH_SR_VPP | FLASH_SR_ERASE; return; }
    if (!st->geo.size) { st->sr |= FLASH_SR_ERASE; return; }
    /* LRS13A1 5.4: skip software-locked blocks and WP#-protected boot
     * blocks. SR.1 samples protection at command admission (section 6). */
    flash_pending(st, FLASH_OP_CHIP_ERASE, st->geo.base, st->wp_high,
                  st->geo.size, SHARP_CHIP_ERASE_CYCLES);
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
    // Intel B3 section 3.2.3: status is selected for the whole device. In
    // x16 mode DQ15..8 are zero. ARM word reads comprise two x16 transfers;
    // byte reads select the corresponding lane in the big-endian word.
    if (st->mode == 1) {
        uint32_t sr = st->busy ? st->sr & ~FLASH_SR_READY : st->sr | FLASH_SR_READY;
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

// Handles a write to the flash region (command or program data).
static void flash_command(FlashState *st, uint8_t *mem, uint32_t mem_mask,
                 uint32_t addr, uint32_t value, int size) {
    st->cmds++;                      // DIAG: any write to the flash region
    if (st->reset_asserted) return;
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
                /* LRS13A1 12.5: sub-600us repeated resume intervals do
                 * not provide the nominal erase duration. This digital
                 * model discards the uncommitted interval on early suspend;
                 * it does not infer the part's analogue erase-pulse timing. */
                uint64_t lost = st->suspend_cycle -
                    (st->erase_resume_deadline - SHARP_RESUME_CYCLES);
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
                if (st->command_set == FLASH_COMMAND_C3) st->mode = 3;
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
                if (st->command_set == FLASH_COMMAND_SHARP_LRS13A1 &&
                    st->pending_kind == FLASH_OP_ERASE)
                    st->erase_resume_deadline = UINT64_MAX - st->cycle < SHARP_RESUME_CYCLES
                        ? UINT64_MAX : st->cycle + SHARP_RESUME_CYCLES;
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
        case 0x30:            if (st->command_set == FLASH_COMMAND_SHARP_LRS13A1) {
                                  st->erase = 2; st->mode = 1;
                              }
                              break;
        case 0xD0:            st->mode = 1; break;                       // no operation awaiting resume
        case 0x70:            st->mode = 1; break;                       // read-status
        case 0x50:            st->sr = 0; st->busy = 0; break;      // clear status register
        case 0x90:            st->mode = 2; break;                       // read-id / autoselect (mfr+device ID)
        case 0x98:            if (st->command_set == FLASH_COMMAND_C3) st->mode = 3;
                              break;
        case 0xC0:            if (st->geo.protection.enabled) {
                                  st->pr_prog = 1; st->mode = 1;
                              }
                              break;                                      // C3 protection-program setup
        case 0x60:            if (st->command_set == FLASH_COMMAND_C3 ||
                                  st->command_set == FLASH_COMMAND_SHARP_LRS13A1) {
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
