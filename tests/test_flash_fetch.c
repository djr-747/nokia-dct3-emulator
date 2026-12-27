#include "core/dct3_core.h"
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

int main(void) {
    test_thumb_wait_decode();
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
