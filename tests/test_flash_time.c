#include "hw/flash/flash.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint8_t mem[0x20000];

static void persistence(void)
{
    FlashState st;
    const uint32_t mask = sizeof mem - 1u;
    const uint32_t boundary = 0x10000;
    FlashGeometry geo = { .size = sizeof mem, .eeprom_base = boundary };
    memset(mem, 0xff, sizeof mem);
    flash_init(&st, &geo);

    /* A save between admission and completion still sees the old bytes. */
    flash_write(&st, mem, mask, boundary, 0x40, 2);
    flash_write(&st, mem, mask, boundary, 0x4567, 2);
    assert(st.eeprom_programs == 1 && !st.eeprom_generation);
    flash_advance_to(&st, mem, mask, st.deadline - 1u);
    assert(mem[boundary] == 0xff && !st.eeprom_generation);
    flash_advance_to(&st, mem, mask, st.deadline);
    uint32_t first = st.eeprom_generation;
    assert(first && mem[boundary] == 0x45 && mem[boundary + 1] == 0x67);

    /* A second pulse with the same data, or an actual change just outside
     * the partition, must not publish another settings generation. */
    for (uint32_t addr = boundary - 2; addr <= boundary; addr += 2) {
        flash_write(&st, mem, mask, addr, 0x40, 2);
        flash_write(&st, mem, mask, addr, 0x4567, 2);
        flash_advance_to(&st, mem, mask, st.deadline);
        assert(mem[addr] == 0x45 && st.eeprom_generation == first);
    }
    assert(st.programs == 3 && st.eeprom_programs == 2);

    /* Erase as the only operation after a fresh power-on. */
    flash_init(&st, &geo);
    flash_write(&st, mem, mask, boundary, 0x20, 2);
    flash_write(&st, mem, mask, boundary, 0xd0, 2);
    flash_advance_to(&st, mem, mask, st.deadline - 1u);
    assert(mem[boundary] == 0x45 && !st.eeprom_generation);
    flash_advance_to(&st, mem, mask, st.deadline);
    assert(mem[boundary] == 0xff && mem[boundary - 2] == 0x45);
    assert(st.eeprom_generation && !st.eeprom_programs);
    first = st.eeprom_generation;
    flash_write(&st, mem, mask, boundary, 0x20, 2);
    flash_write(&st, mem, mask, boundary, 0xd0, 2);
    flash_advance_to(&st, mem, mask, st.deadline);
    assert(st.erases == 2 && st.eeprom_generation == first);

    /* This API reserves zero for a run without any changes. */
    st.eeprom_generation = UINT32_MAX;
    flash_write(&st, mem, mask, mask, 0x40, 1);
    flash_write(&st, mem, mask, mask, 0x5a, 1);
    flash_advance_to(&st, mem, mask, st.deadline);
    assert(mem[mask] == 0x5a && st.eeprom_generation == 1);

    /* A board with an external serial chip has no NOR settings tail. */
    geo.eeprom_base = 0;
    flash_init(&st, &geo);
    flash_write(&st, mem, mask, boundary, 0x40, 2);
    flash_write(&st, mem, mask, boundary, 0x4567, 2);
    flash_advance_to(&st, mem, mask, st.deadline);
    assert(mem[boundary] == 0x45 && st.programs == 1);
    assert(!st.eeprom_programs && !st.eeprom_generation);
}

int main(void)
{
    persistence();
    FlashState st;
    FlashGeometry geo = { .size = sizeof mem, .eeprom_base = 0x10000 };
    const uint32_t addr = 0x1e000, mask = sizeof mem - 1;
    memset(mem, 0xff, sizeof mem);
    flash_init(&st, &geo);
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0x1234, 2);
    assert(mem[addr] == 0xff && mem[addr + 1] == 0xff);
    /* Polling is observation: without advancing time it cannot complete WSM. */
    for (unsigned i = 0; i < 128; i++)
        assert(!(flash_read(&st, mem, mask, addr, 2, 0) & 0x80));
    flash_advance_to(&st, mem, mask, 285);
    assert(mem[addr] == 0xff && st.busy);
    /* Invalid commands while busy cannot cancel, replace or finish work. */
    flash_write(&st, mem, mask, addr, 0x50, 2);
    flash_write(&st, mem, mask, addr, 0xff, 2);
    flash_write(&st, mem, mask, addr + 2, 0x40, 2);
    assert(st.busy && st.mode == 1);
    flash_advance_to(&st, mem, mask, 286);
    assert(!st.busy && !st.deadline);
    assert(mem[addr] == 0x12 && mem[addr + 1] == 0x34);
    assert(flash_read(&st, mem, mask, addr, 2, 0) & 0x80);
    assert(flash_read(&st, mem, mask, 0x20, 2, 0xabcd) == 0x80);
    assert(flash_read(&st, mem, mask, 0x20, 4, 0xabcdef01) == 0x00800080);
    assert(flash_read(&st, mem, mask, 0x20, 1, 0xab) == 0);
    assert(flash_read(&st, mem, mask, 0x21, 1, 0xcd) == 0x80);

    /* Completion occurs without a poll and respects NOR 1->0 programming. */
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0xf0ff, 2);
    flash_advance_to(&st, mem, mask, 572);
    assert(mem[addr] == 0x10 && mem[addr + 1] == 0x34);

    /* Saved pending state completes at its saved deadline, not load/read count. */
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0x0080, 2);
    FlashState saved = st;
    uint8_t saved_word[2] = { mem[addr], mem[addr + 1] };
    flash_advance_to(&st, mem, mask, 858);
    st = saved;
    memcpy(mem + addr, saved_word, sizeof saved_word);
    flash_advance_to(&st, mem, mask, 857);
    assert(mem[addr] == 0x10 && mem[addr + 1] == 0x34);
    flash_advance_to(&st, mem, mask, 858);
    assert(mem[addr] == 0 && mem[addr + 1] == 0);

    /* Parameter-block erasure is delayed and cannot touch its neighbour. */
    mem[addr - 1] = 0;
    flash_write(&st, mem, mask, addr, 0x20, 2);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 6500857);
    assert(mem[addr] == 0 && st.busy);
    flash_advance_to(&st, mem, mask, 6500858);
    assert(mem[addr] == 0xff && mem[addr + 0x1fff] == 0xff);
    assert(mem[addr - 1] == 0 && !st.busy);

    /* Intel B3 table 7 samples Vpp at admission and before verification.
     * A low supply at verification cannot report a successful program. */
    flash_init(&st, &geo);
    mem[addr] = mem[addr + 1u] = 0xff;
    mem[addr - 1u] = 0xa5;
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0x1234, 2);
    flash_advance_to(&st, mem, mask, 100);
    st.vpp = 0;
    flash_advance_to(&st, mem, mask, 285);
    assert(st.busy && mem[addr] == 0xff);
    flash_advance_to(&st, mem, mask, 286);
    assert(!st.busy && (st.sr & 0x18u) == 0x18u);
    assert(st.eeprom_generation && !mem[addr]); /* Vpp loss changed the word */
    assert(st.interrupted_operations == 1u && mem[addr - 1u] == 0xa5);
    st.vpp = 1;
    flash_advance_to(&st, mem, mask, 1000);
    assert(!st.pending_kind && (st.sr & 0x18u) == 0x18u);

    /* OTP lock and user words share the same delayed completion contract. */
    geo.protection.enabled = 1;
    memset(geo.protection.bytes, 0xff, sizeof geo.protection.bytes);
    flash_init(&st, &geo);
    flash_write(&st, mem, mask, 0, 0xc0, 2);
    flash_write(&st, mem, mask, 0x10a, 0x1234, 2);
    assert(st.geo.protection.bytes[10] == 0xff);
    flash_advance_to(&st, mem, mask, 286);
    assert(st.geo.protection.bytes[10] == 0x12);
    assert(st.geo.protection.bytes[11] == 0x34);

    /* Deliberate geometry timing replaces nominal defaults. */
    geo.program_cycles = 17;
    mem[addr] = mem[addr + 1u] = 0xff; /* fresh array after failed-word case */
    flash_init(&st, &geo);
    flash_write(&st, mem, mask, addr, 0x40, 1);
    flash_write(&st, mem, mask, addr, 0x55, 1);
    flash_advance_to(&st, mem, mask, 16);
    assert(mem[addr] == 0xff && st.busy);
    flash_advance_to(&st, mem, mask, 17);
    assert(mem[addr] == 0x55 && !st.busy);
    /* An unbound owner must not silently discard a due persistent result. */
    flash_write(&st, mem, mask, addr + 1, 0x40, 1);
    flash_write(&st, mem, mask, addr + 1, 0xaa, 1);
    flash_advance_to(&st, NULL, mask, 34);
    assert(st.busy && mem[addr + 1] == 0xff);
    flash_advance_to(&st, mem, mask, 34);
    assert(!st.busy && mem[addr + 1] == 0xaa);

    /* Suspend acknowledgement has latency and freezes work at its due time,
     * even when the owner's next advance overshoots normal completion. */
    geo.program_cycles = 1000;
    geo.suspend_cycles = 7;
    flash_init(&st, &geo);
    mem[addr] = mem[addr + 1] = 0xff;
    flash_advance_to(&st, mem, mask, 100);
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0x0000, 2);
    flash_advance_to(&st, mem, mask, 200);
    flash_write(&st, mem, mask, addr, 0xb0, 2);
    assert(st.busy && st.deadline == 207);
    flash_advance_to(&st, mem, mask, 206);
    assert(st.busy && !st.suspended);
    flash_advance_to(&st, mem, mask, 2000);
    assert(!st.busy && st.suspended && !st.deadline);
    assert(st.remaining_cycles == 893 && mem[addr] == 0xff);
    assert((flash_read(&st, mem, mask, addr, 2, 0) & 0x84) == 0x84);
    flash_write(&st, mem, mask, addr + 2, 0x40, 2);
    assert(!st.prog); /* cannot start another program while program-suspended */
    flash_write(&st, mem, mask, addr, 0xff, 2);
    assert(flash_read(&st, mem, mask, addr + 0x2000, 2, 0x5678) == 0x5678);
    flash_advance_to(&st, mem, mask, 10000);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    assert(st.busy && !st.suspended && st.deadline == 10893);
    flash_advance_to(&st, mem, mask, 10892);
    assert(mem[addr] == 0xff);
    flash_advance_to(&st, mem, mask, 10893);
    assert(mem[addr] == 0 && !st.busy);

    /* A different block may be programmed while an erase is suspended.
     * Completing that program must restore the still-suspended erase. */
    geo.program_cycles = 100;
    geo.param_erase_cycles = 1000;
    flash_init(&st, &geo);
    uint32_t other = addr - 0x2000;
    mem[other] = mem[other + 1] = 0xff;
    flash_write(&st, mem, mask, addr, 0x20, 2);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 100);
    flash_write(&st, mem, mask, addr, 0xb0, 2);
    flash_advance_to(&st, mem, mask, 2000);
    assert(st.suspended && st.remaining_cycles == 893);
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0x1234, 2);
    assert(st.suspended && !st.busy && (st.sr & 0x10));
    flash_write(&st, mem, mask, other, 0x40, 2);
    flash_write(&st, mem, mask, other, 0x1234, 2);
    assert(st.busy && st.suspended_erase.valid && (st.sr & 0x40));
    assert(!st.eeprom_generation);
    flash_advance_to(&st, mem, mask, 2100);
    uint32_t saved_program = st.eeprom_generation;
    assert(saved_program);
    assert(mem[other] == 0x12 && mem[other + 1] == 0x34);
    assert(st.suspended && !st.busy && st.pending_kind == 2);
    assert(st.remaining_cycles == 893 && !st.suspended_erase.valid);
    flash_advance_to(&st, mem, mask, 3000);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    assert(st.busy && st.deadline == 3893);
    flash_advance_to(&st, mem, mask, 3892);
    assert(mem[addr] == 0 && st.eeprom_generation == saved_program);
    flash_advance_to(&st, mem, mask, 3893);
    assert(st.eeprom_generation != saved_program);
    assert(mem[addr] == 0xff && mem[other] == 0x12 && !st.busy);
    flash_write(&st, mem, mask, 0, 0x90, 2);
    assert(flash_read(&st, mem, mask, 0, 4, 0) == 0x00898890);

    /* Physical reset aborts pending work; it must not promise atomic rollback
     * or silently finish a queued erase after power has been restored. */
    flash_init(&st, &geo);
    mem[addr] = 0x5a;
    mem[addr - 1] = 0xa5;
    flash_write(&st, mem, mask, addr, 0x20, 2);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    assert(flash_set_reset(&st, mem, mask, 100, 1) == 0);
    assert(st.reset_asserted && !st.busy && !st.deadline);
    assert(st.interrupted_operations == 1 && mem[addr] == 0);
    assert(mem[addr - 1] == 0xa5);
    assert(flash_read(&st, mem, mask, addr, 2, 0) == 0xffff);
    flash_write(&st, mem, mask, addr, 0x40, 2);
    assert(!st.prog);
    assert(flash_set_reset(&st, mem, mask, 200, 0) == 0);
    flash_advance_to(&st, mem, mask, 5000);
    assert(mem[addr] == 0 && !st.pending_kind);

    /* A completed program survives reset, and the suspended parent and active
     * child are both invalidated if reset instead interrupts two operations. */
    flash_init(&st, &geo);
    mem[other] = mem[other + 1] = 0xff;
    flash_write(&st, mem, mask, other, 0x40, 2);
    flash_write(&st, mem, mask, other, 0x1234, 2);
    assert(flash_set_reset(&st, mem, mask, 100, 1) == 0);
    assert(mem[other] == 0x12 && !st.interrupted_operations);
    assert(flash_set_reset(&st, mem, mask, 100, 0) == 0);
    flash_write(&st, mem, mask, addr, 0x20, 2);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 200);
    flash_write(&st, mem, mask, addr, 0xb0, 2);
    flash_advance_to(&st, mem, mask, 207);
    flash_write(&st, mem, mask, other, 0x40, 2);
    flash_write(&st, mem, mask, other, 0x0011, 2);
    assert(flash_set_reset(&st, mem, mask, 210, 1) == 0);
    assert(st.interrupted_operations == 2);
    assert(mem[addr] == 0 && mem[other] == 0 && mem[other + 1] == 0);
    assert(mem[addr - 1] == 0xa5 && !st.suspended_erase.valid);

    /* CPU-only owner clock rebase retains the unelapsed operation duration. */
    flash_init(&st, &geo);
    flash_write(&st, mem, mask, addr, 0x20, 2);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 100);
    assert(flash_rebase_time(&st, 0) == 0);
    assert(st.cycle == 0 && st.deadline == 900 && st.busy);
    flash_advance_to(&st, mem, mask, 899);
    assert(mem[addr] == 0);
    flash_advance_to(&st, mem, mask, 900);
    assert(mem[addr] == 0xff);
    /* Sharp LRS13A1 nominal 3V timing is not the Intel B3 timing.
     * The reduced backing geometry keeps the fixture small. */
    FlashGeometry sharp = { .size = sizeof mem, .eeprom_base = 0x10000,
                           .id_manufacturer = 0x00b0, .id_device = 0x00ea };
    flash_init(&st, &sharp);
    assert(st.geo.program_cycles == 33u * 13u);
    assert(st.geo.param_program_cycles == 36u * 13u);
    assert(st.geo.param_erase_cycles == 7800000u && st.geo.main_erase_cycles == 15600000u);
    assert(st.geo.suspend_cycles == 6u * 13u && st.geo.erase_suspend_cycles == 16u * 13u);
    flash_write(&st, mem, mask, addr, 0x40, 2);
    flash_write(&st, mem, mask, addr, 0, 2);
    assert(st.deadline == 36u * 13u); /* 4K-word parameter block */
    flash_advance_to(&st, mem, mask, 467);
    assert(st.busy);
    flash_advance_to(&st, mem, mask, 468);
    assert(!st.busy && mem[addr] == 0);
    mem[0x8000] = mem[0x8001] = 0xff;
    flash_write(&st, mem, mask, 0x8000, 0x40, 2);
    flash_write(&st, mem, mask, 0x8000, 0x1234, 2);
    assert(st.deadline == 468u + 33u * 13u); /* 32K-word main block */
    flash_advance_to(&st, mem, mask, st.deadline);
    assert(mem[0x8000] == 0x12 && mem[0x8001] == 0x34);
    flash_write(&st, mem, mask, addr, 0x20, 2);
    flash_write(&st, mem, mask, addr, 0xd0, 2);
    flash_advance_to(&st, mem, mask, 1000);
    flash_write(&st, mem, mask, addr, 0xb0, 2);
    assert(st.deadline == 1208);
    flash_advance_to(&st, mem, mask, 1207);
    assert(st.busy);
    flash_advance_to(&st, mem, mask, 1208);
    assert(st.suspended && !st.busy && mem[addr] == 0);
    /* The advertised part must agree with the configured board capacity. */
    FlashGeometry intel = { .size = 0x400000u };
    flash_init(&st, &intel);
    flash_write(&st, mem, mask, 0, 0x90, 2);
    assert(flash_read(&st, mem, mask, 2, 2, 0) == 0x8896u);
    intel.size = 0x100000u;
    flash_init(&st, &intel);
    flash_write(&st, mem, mask, 0, 0x90, 2);
    assert(flash_read(&st, mem, mask, 2, 2, 0) == 0x8892u);
    puts("flash time contracts PASS");
    return 0;
}
