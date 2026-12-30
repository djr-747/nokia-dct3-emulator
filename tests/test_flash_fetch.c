#include "core/dct3_thumb_scan.h"
#include "hw/flash/flash.h"

#include <assert.h>
#include <stdio.h>

typedef struct {
    DCT3Core *core;
    FlashState flash;
    unsigned fetch_callbacks;
} Fixture;

static uint32_t fetch_id(void *ctx, uint32_t address, int size) {
    Fixture *f = ctx;
    return flash_read(&f->flash, f->core->ram, DCT3_RAM_MASK, address, size, UINT32_MAX);
}

static const uint32_t *fetch_view(void *ctx, uint32_t *mask,
                                 dct3_io2_fetch_read_fn *read) {
    Fixture *f = ctx;
    f->fetch_callbacks++;
    *read = f->flash.mode >= 2 ? fetch_id : NULL;
    return flash_fetch_words(&f->flash, mask);
}

static uint32_t read_flash(void *ctx, uint32_t pc, uint32_t addr, int size,
                             uint32_t value) {
    Fixture *f = ctx;
    (void)pc;
    return flash_read(&f->flash, f->core->ram, DCT3_RAM_MASK, addr, size, value);
}

static void write_flash(void *ctx, uint32_t pc, uint32_t addr, int size,
                         uint32_t value) {
    Fixture *f = ctx;
    (void)pc;
    flash_write(&f->flash, f->core->ram, DCT3_RAM_MASK, addr, value, size);
}

static void command(Fixture *f, uint32_t addr, uint16_t value) {
    /* STRH r1,[r2] from SRAM: exercise the actual instruction/bus entry. */
    dct3_write16(f->core, 0x100000, 0x8011);
    f->core->cpu.gprs[1] = value;
    f->core->cpu.gprs[2] = addr;
    dct3_core_force_pc_cpsr(f->core, 0x100001, 0x3f, 0);
    dct3_step(f->core);
}

static void test_thumb_wait_decode(void)
{
    DCT3Core *core = dct3_core_create();
    assert(core);
    const uint32_t loop = 0x2367eu; /* The four instructions cross a 64-byte block edge. */
    const uint32_t gate = 0x173001u;
    dct3_write16(core, loop, 0x799du);      /* LDRB r5, [r3, #6] */
    dct3_write16(core, loop + 2u, 0x2d00u); /* CMP r5, #0 */
    dct3_write16(core, loop + 4u, 0xd0f0u); /* BEQ outside the loop */
    dct3_write16(core, loop + 6u, 0xe7fbu); /* B loop */
    core->cpu.gprs[3] = gate - 6u;
    Dct3ThumbWait wait;
    for (unsigned phase = 0; phase < 8u; phase += 2u) {
        dct3_core_force_pc_cpsr(core, (loop + phase) | 1u, 0x3f, 0);
        assert(dct3_thumb_wait_phase(core->cpu.prefetch[0]) == phase);
        assert(dct3_thumb_wait_decode(core, phase, &wait));
        assert(wait.spin == loop && wait.gate == gate && wait.value_register == 5u);
    }

    core->ram[gate] = 0x82;
    dct3_core_force_pc_cpsr(core, loop | 1u, 0x3f, 0);
    const int32_t cycles = core->cpu.cycles;
    dct3_run(core, 4);
    assert(core->cpu.cycles - cycles == 12);
    assert(core->cpu.gprs[5] == 0x82 && core->cpu.cpsr.c && !core->cpu.cpsr.z);
    assert((uint32_t)core->cpu.gprs[ARM_PC] == loop + 2u);

    dct3_core_force_pc_cpsr(core, (loop + 6u) | 1u, 0x3f, 0);
    dct3_set_io_hooks(core, NULL, gate - 1u, gate + 1u, read_flash, NULL);
    assert(!dct3_thumb_wait_decode(core, 6u, &wait));
    dct3_set_io_hooks(core, NULL, 0, 0, NULL, NULL);
    /* The native batch reads this address directly. A ROM page
     * cannot supply the byte. After remap use the physical RAM index. */
    core->cpu.gprs[3] = 0x82803 - 6;
    dct3_map_arm_boot_rom(core, true);
    assert(!dct3_thumb_wait_decode(core, 6u, &wait));
    core->cpu.memory.store8(&core->cpu, DCT3_BUSC + 2, 0x65, NULL);
    assert(dct3_thumb_wait_decode(core, 6u, &wait));
    assert(wait.gate == 0x102803);
    dct3_write16(core, loop + 4u, 0xd0fcu); /* BEQ into the loop */
    assert(!dct3_thumb_wait_decode(core, 6u, &wait));
    dct3_write16(core, loop + 4u, 0xd0f0u);
    dct3_write16(core, loop + 6u, 0xe7fcu); /* Change after it was prefetched. */
    assert(!dct3_thumb_wait_decode(core, 6u, &wait));
    dct3_core_destroy(core);
}

static void assert_same_turn(const struct ARMCore *cpu, const struct ARMCore *batch)
{
    for (unsigned i = 0; i < 16; ++i)
        assert(cpu->gprs[i] == batch->gprs[i]);
    assert(cpu->cpsr.packed == batch->cpsr.packed && cpu->cycles == batch->cycles);
    assert(cpu->prefetch[0] == batch->prefetch[0] && cpu->prefetch[1] == batch->prefetch[1]);
}

static void test_thumb_nops(void)
{
    DCT3Core *core = dct3_core_create();
    assert(core);
    struct ARMCore *cpu = &core->cpu;
    for (unsigned align = 0; align < 2; ++align) {
        const uint32_t start = 0x2457cu + 2u * align;
        for (unsigned len = 2; len <= 66; ++len) {
            for (unsigned i = 0; i < len; ++i)
                dct3_write16(core, start + 2u * i, 0x46c0u);
            /* An actual store and a flag-setting instruction end the delay. */
            dct3_write16(core, start + 2u * len, 0x701du);
            dct3_write16(core, start + 2u * len + 2u, 0x0000u);
            dct3_core_force_pc_cpsr(core, start | 1u, 0xb000003fu, 0);
            cpu->gprs[8] = -1234;
            assert(dct3_thumb_nop_count(cpu, 1) == 0);
            assert(dct3_thumb_nop_count(cpu, 2) == 2);
            assert(dct3_thumb_nop_count(cpu, 256) == len);
            const struct ARMCore initial = *cpu;
            for (unsigned n = 1; n <= len; ++n) {
                struct ARMCore batch = initial;
                dct3_thumb_nop_retire(&batch, n);
                dct3_step(core);
                assert_same_turn(cpu, &batch);
                assert(cpu->cycles == initial.cycles + (int32_t)(2u * n));
            }
            assert(!dct3_thumb_nop_entry(cpu));
        }
        dct3_core_force_pc_cpsr(core, start | 1u, 0x3fu, 0);
        dct3_write16(core, start + 2u, 0x0000u);
        assert(!dct3_thumb_nop_count(cpu, 256)); /* stale second fetch */
        dct3_write16(core, start + 2u, 0x46c0u);
        cpu->memory.activeSeqCycles16 = 2;
        assert(!dct3_thumb_nop_count(cpu, 256));
        cpu->memory.activeSeqCycles16 = 1;
        cpu->memory.fetchOverrideRead = fetch_id;
        assert(!dct3_thumb_nop_count(cpu, 256));
        cpu->memory.fetchOverrideRead = NULL;
        cpu->gprs[ARM_PC] = DCT3_RAM_SIZE - 4;
        assert(!dct3_thumb_nop_count(cpu, 256));
    }
    dct3_core_destroy(core);
}

static void test_thumb_register_scan(void)
{
    DCT3Core *core = dct3_core_create();
    assert(core);
    struct ARMCore *cpu = &core->cpu;
    const uint32_t start = 0x2347cu;
    const uint16_t words[] = {0x086du, 0x042du, 0x0c2du, 0x421du, 0xd1fau};
    for (unsigned i = 0; i < THUMB_SCAN_STEPS; ++i)
        dct3_write16(core, start + 2u * i, words[i]);
    Dct3ThumbScan scan;
    for (unsigned turn = 1; turn <= 16; ++turn) {
        dct3_core_force_pc_cpsr(core, start | 1u, 0xf000003fu, 0);
        cpu->gprs[5] = -1;
        cpu->gprs[3] = 0xffff;
        assert(dct3_thumb_scan_entry(cpu));
        assert(dct3_thumb_scan_decode(cpu, &scan) && scan.turns == 16);
        struct ARMCore batch = *cpu;
        dct3_thumb_scan_retire(&batch, &scan, turn);
        for (unsigned i = 0; i < turn * THUMB_SCAN_STEPS; ++i)
            dct3_step(core);
        assert_same_turn(cpu, &batch);
    }
    cpu->gprs[5] = 0x8000u;
    cpu->gprs[3] = 0x7400u;
    assert(dct3_thumb_scan_decode(cpu, &scan) && scan.turns == 3);
    cpu->gprs[3] = 0;
    assert(!dct3_thumb_scan_decode(cpu, &scan));
    cpu->gprs[3] = 0x7fffu;
    for (unsigned i = 0; i < THUMB_SCAN_STEPS; ++i) {
        dct3_write16(core, start + 2u * i, words[i] ^ 1u);
        assert(!dct3_thumb_scan_decode(cpu, &scan));
        dct3_write16(core, start + 2u * i, words[i]);
    }
    dct3_core_destroy(core);
}

static void test_thumb_byte_scan(void)
{
    Fixture f = {0};
    const FlashGeometry geo = { .base = 0x200000, .size = 0x20000, .eeprom_base = 0x210000 };
    flash_init(&f.flash, &geo);
    DCT3Core *core = f.core = dct3_core_create();
    assert(core);
    struct ARMCore *cpu = &core->cpu;
    const uint32_t hi = geo.base + geo.size;
    dct3_set_io_hooks(core, &f, 0, 0, read_flash, write_flash);
    dct3_set_io_range2(core, geo.base, hi);
    dct3_set_io2_fetch_hook(core, &f, fetch_view);
    for (unsigned align = 0; align < 2; ++align) {
        const uint32_t start = geo.base + 0x80u + 2u * align;
        const uint32_t literal = ((start + 6u) & ~3u) + 32u;
        const uint8_t byte = align ? 0x5au : 0xffu;
        const uint16_t words[] = {0x3301, 0x4d08, 0x42ab, 0xd204, 0x781d, 0x2d00 | byte, 0xd0f8};
        for (unsigned i = 0; i < THUMB_BYTE_SCAN_STEPS; ++i)
            dct3_write16(core, start + 2u * i, words[i]);
        dct3_write32(core, literal, hi);
        const uint32_t ptr = hi - 37u;
        for (unsigned i = 1; i <= 36; ++i)
            core->ram[ptr + i] = byte;
        Dct3ThumbScan scan;
        for (unsigned n = 1; n <= 36; ++n) {
            dct3_core_force_pc_cpsr(core, start | 1u, 0xf000003fu, 0);
            cpu->gprs[3] = (int32_t)ptr;
            cpu->gprs[5] = -1;
            assert(dct3_thumb_byte_scan_entry(cpu));
            assert(dct3_thumb_byte_scan_decode(core, 40, &scan) && scan.turns == 36);
            struct ARMCore batch = *cpu;
            dct3_thumb_scan_retire(&batch, &scan, n);
            const int32_t stamp = cpu->cycles;
            for (unsigned i = 0; i < n * scan.steps; ++i) {
                dct3_step(core);
                const unsigned offset = i / scan.steps * 19 + scan.stamps[i % scan.steps];
                assert(cpu->cycles == stamp + (int32_t)offset);
            }
            assert_same_turn(cpu, &batch);
        }
        assert(!dct3_thumb_byte_scan_decode(core, 40, &scan)); /* next ADD reaches end */
        cpu->gprs[3] = (int32_t)ptr;
        assert(dct3_thumb_byte_scan_decode(core, 4, &scan) && scan.turns == 4);
        core->ram[ptr + 9u] = 0;
        assert(dct3_thumb_byte_scan_decode(core, 40, &scan) && scan.turns == 8);
        dct3_write32(core, literal, ptr + 3u);
        assert(dct3_thumb_byte_scan_decode(core, 40, &scan) && scan.turns == 2);
        dct3_write32(core, literal, hi + 1u);
        assert(!dct3_thumb_byte_scan_decode(core, 40, &scan));
        dct3_write32(core, literal, hi);
        core->timed_fetch = true;
        assert(!dct3_thumb_byte_scan_decode(core, 40, &scan));
        core->timed_fetch = false;
        assert(!dct3_thumb_byte_scan_decode(core, 0, &scan));
        cpu->gprs[3] = (int32_t)geo.base - 1;
        assert(!dct3_thumb_byte_scan_decode(core, 40, &scan));
        cpu->gprs[3] = (int32_t)ptr;
        for (unsigned i = 0; i < THUMB_BYTE_SCAN_STEPS; ++i) {
            dct3_write16(core, start + 2u * i, words[i] ^ 0x100u);
            assert(!dct3_thumb_byte_scan_decode(core, 40, &scan));
            dct3_write16(core, start + 2u * i, words[i]);
        }
        core->ram[ptr + 1u] = 0;
        assert(!dct3_thumb_byte_scan_decode(core, 40, &scan));
    }
    dct3_core_destroy(core);
}

int main(void) {
    test_thumb_wait_decode();
    test_thumb_nops();
    test_thumb_register_scan();
    test_thumb_byte_scan();
    Fixture f = {0};
    FlashGeometry geo = { .base = 0x200000, .size = 0x20000,
                          .eeprom_base = 0x210000 };
    uint32_t thumb = geo.base + 0x40, arm = geo.base + 0x80;
    uint32_t nv = geo.base + 0x1e000;
    f.core = dct3_core_create();
    assert(f.core);
    flash_init(&f.flash, &geo);
    dct3_set_io_hooks(f.core, &f, 0, 0, read_flash, write_flash);
    dct3_set_io_range2(f.core, geo.base, geo.base + geo.size);
    dct3_set_io2_fetch_hook(f.core, &f, fetch_view);
    dct3_write16(f.core, thumb, 0x2011); /* MOV r0,#17 */
    dct3_write32(f.core, arm, 0xe3a00011);
    command(&f, geo.base, 0x70);
    dct3_core_force_pc_cpsr(f.core, thumb | 1, 0x3f, 0);
    f.core->cpu.gprs[0] = 3;
    dct3_step(f.core); /* ready status 0080 is Thumb LSL r0,r0,#2 */
    assert(dct3_reg(f.core, 0) == 12);
    dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0x00800080);

    command(&f, nv, 0x40);
    command(&f, nv, 0x1234);
    dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0 && f.core->cpu.prefetch[1] == 0);
    unsigned callbacks = f.fetch_callbacks;
    flash_advance_to(&f.flash, f.core->ram, DCT3_RAM_MASK, f.flash.deadline);
    dct3_step(f.core);
    assert(f.core->cpu.prefetch[1] == 0x00800080);
    assert(f.fetch_callbacks == callbacks); /* event updates the driven image */

    command(&f, geo.base, 0xff);
    dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0xe3a00011);
    dct3_step(f.core);
    assert(dct3_reg(f.core, 0) == 17);
    command(&f, geo.base, 0x90);
    dct3_core_force_pc_cpsr(f.core, geo.base, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0x00898890);
    {
        /* The low page can remain mapped while a secondary loader
         * reads the external device. Neither view shadows the other. */
        dct3_map_arm_boot_rom(f.core, true);
        callbacks = f.fetch_callbacks;
        dct3_core_force_pc_cpsr(f.core, 0xFF04, 0x1f, 0);
        assert(f.core->cpu.prefetch[0] == dct3_read32(f.core, 4));
        dct3_core_force_pc_cpsr(f.core, geo.base, 0x1f, 0);
        assert(f.core->cpu.prefetch[0] == 0x00898890);
        assert(f.fetch_callbacks == callbacks);
        command(&f, geo.base, 0x70);
        dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
        assert(f.core->cpu.prefetch[0] == 0x00800080);
        dct3_core_force_pc_cpsr(f.core, thumb | 1, 0x3f, 0);
        assert(f.core->cpu.prefetch[0] == 0x0080);
        /* Release the ROM through the repeated bus controller.
         * The same SRAM routine must execute while the chip returns
         * status, a sparse ID and then the normal array. */
        dct3_write32(f.core, 0x102800, 0xe3a0302a); /* MOV r3,#42 */
        dct3_write16(f.core, 0x102804, 0x232b);     /* MOV r3,#43 */
        f.core->cpu.memory.store8(&f.core->cpu, 0xc0002, 0x65, NULL);
        assert(f.core->cpu.memory.load8(&f.core->cpu, DCT3_BUSC + 2, NULL) == 0x65);
        dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
        assert(f.core->cpu.prefetch[0] == 0x00800080);
        dct3_core_force_pc_cpsr(f.core, 0x82800, 0x1f, 0);
        dct3_step(f.core);
        assert(dct3_reg(f.core, 3) == 42);
        command(&f, geo.base, 0x90);
        dct3_core_force_pc_cpsr(f.core, geo.base, 0x1f, 0);
        assert(f.core->cpu.prefetch[0] == 0x00898890);
        dct3_core_force_pc_cpsr(f.core, 0x2805, 0x3f, 0);
        dct3_step(f.core);
        assert(dct3_reg(f.core, 3) == 43);
        command(&f, geo.base, 0xff);
        assert(!f.core->cpu.memory.fetchOverrideRead);
        dct3_core_force_pc_cpsr(f.core, 0x82800, 0x1f, 0);
        dct3_step(f.core);
        assert(dct3_reg(f.core, 3) == 42);
        dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
        assert(f.core->cpu.prefetch[0] == 0xe3a00011);
    }
    command(&f, geo.base, 0xff);

    /* Physical pin/lifecycle changes refresh the binding explicitly. */
    assert(flash_set_reset(&f.flash, f.core->ram, DCT3_RAM_MASK, 286, 1) == 0);
    dct3_refresh_io2_fetch(f.core);
    dct3_core_force_pc_cpsr(f.core, arm, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == UINT32_MAX);
    assert(flash_set_reset(&f.flash, f.core->ram, DCT3_RAM_MASK, 288, 0) == 0);
    dct3_refresh_io2_fetch(f.core);
    dct3_write16(f.core, thumb + 2, 0xe7fe); /* B . */
    dct3_core_force_pc_cpsr(f.core, (thumb + 2) | 1, 0x3f, 0);
    callbacks = f.fetch_callbacks;
    dct3_run(f.core, 50);
    assert(f.fetch_callbacks == callbacks); /* no per-instruction/branch callback */

    /* Sequential prefetch can cross a device boundary without a branch. */
    command(&f, geo.base, 0x70);
    dct3_write16(f.core, geo.base - 4, 0x46c0);
    dct3_write16(f.core, geo.base - 2, 0x46c0);
    dct3_core_force_pc_cpsr(f.core, (geo.base - 4) | 1, 0x3f, 0);
    dct3_step(f.core);
    assert(f.core->cpu.prefetch[1] == 0x80);
    uint32_t end = geo.base + geo.size;
    dct3_write16(f.core, end, 0x2042);
    dct3_core_force_pc_cpsr(f.core, (end - 4) | 1, 0x3f, 0);
    dct3_step(f.core);
    assert(f.core->cpu.prefetch[1] == 0x2042);
    /* A command does not erase instructions fetched before the bus write. */
    command(&f, geo.base, 0xff);
    dct3_write16(f.core, thumb, 0x8011);
    dct3_write16(f.core, thumb + 2, 0x2033);
    dct3_write16(f.core, thumb + 4, 0x2044);
    dct3_write16(f.core, thumb + 6, 0x2055);
    f.core->cpu.gprs[1] = 0x70;
    f.core->cpu.gprs[2] = geo.base;
    dct3_core_force_pc_cpsr(f.core, thumb | 1, 0x3f, 0);
    dct3_step(f.core);
    dct3_step(f.core);
    assert(dct3_reg(f.core, 0) == 0x33);
    dct3_step(f.core);
    assert(dct3_reg(f.core, 0) == 0x44);
    dct3_step(f.core);
    assert(dct3_reg(f.core, 0) == 0x110);

    /* Identifier fetches must use the addressed block's lock state, not
     * repeat the first block's 512-byte image across the device. */
    geo.id_manufacturer = 0x0089;
    geo.id_device = 0x88c4;
    geo.size = 0x400000;
    flash_init(&f.flash, &geo);
    dct3_set_io_range2(f.core, geo.base, geo.base + geo.size);
    command(&f, geo.base, 0x60);
    command(&f, geo.base + 0x10000, 0xd0);
    command(&f, geo.base, 0x90);
    dct3_core_force_pc_cpsr(f.core, geo.base, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0x008988c4);
    dct3_core_force_pc_cpsr(f.core, (geo.base + 4) | 1, 0x3f, 0);
    assert(f.core->cpu.prefetch[0] == 1);
    dct3_core_force_pc_cpsr(f.core, (geo.base + 0x10004) | 1, 0x3f, 0);
    assert(f.core->cpu.prefetch[0] == 0);
    dct3_core_force_pc_cpsr(f.core, geo.base + 0x10000, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == UINT32_MAX);
    assert(f.core->cpu.prefetch[1] == 0x0000ffff);
    command(&f, geo.base, 0x98);
    dct3_core_force_pc_cpsr(f.core, geo.base + 0x20, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0x00510052);
    dct3_core_force_pc_cpsr(f.core, (geo.base + 0x20) | 1, 0x3f, 0);
    assert(f.core->cpu.prefetch[0] == 'Q');

    /* Sharp's high OTP words use the sparse device reader as well. */
    geo.id_manufacturer = 0x00b0;
    geo.id_device = 0x00ea;
    geo.size = 0x200000;
    flash_init(&f.flash, &geo);
    dct3_set_io_range2(f.core, geo.base, geo.base + geo.size);
    command(&f, geo.base, 0xc0);
    command(&f, geo.base + 0x1ffe, 0x1234);
    flash_advance_to(&f.flash, f.core->ram, DCT3_RAM_MASK, f.flash.deadline);
    command(&f, geo.base, 0x90);
    dct3_core_force_pc_cpsr(f.core, geo.base + 0x1ffc, 0x1f, 0);
    assert(f.core->cpu.prefetch[0] == 0xffff1234);
    assert(f.core->cpu.prefetch[1] == UINT32_MAX);
    dct3_core_force_pc_cpsr(f.core, (geo.base + 0x1ffe) | 1u, 0x3f, 0);
    assert(f.core->cpu.prefetch[0] == 0x1234 && f.core->cpu.prefetch[1] == 0xffff);
    dct3_core_destroy(f.core);
    puts("flash instruction fetch contracts PASS");
    return 0;
}
