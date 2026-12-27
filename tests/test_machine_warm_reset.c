#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core/dct3_core.h"
#include "machine/machine.h"
#include "machine/dsp_cold_boot.h"
#include "machine/dsp_domain.h"
#include "hw/mad2/mmio.h"
#include "dsp/host/dsp_hpi.h"
#include "models/model.h"

#define FAIL() do { fprintf(stderr, "warm reset assertion failed at line %d\n", __LINE__); return 1; } while (0)

typedef struct ResetHookCounts {
    unsigned new_boot;
    unsigned rebind;
} ResetHookCounts;

static void on_new_boot(void *opaque) {
    ((ResetHookCounts *)opaque)->new_boot++;
}

static void on_rebind(void *opaque, DCT3Core *core, Dct3Machine *machine) {
    ResetHookCounts *counts = (ResetHookCounts *)opaque;
    if (core && machine) counts->rebind++;
}

static int test_rebuilt_flash_supply(void) {
    const char *models[] = { "3310", "5110" };
    for (unsigned i = 0; i < sizeof models / sizeof models[0]; ++i) {
        const ModelProfile *profile = model_by_name(models[i]);
        DCT3Core *core = dct3_core_create();
        Dct3Machine *machine = calloc(1, sizeof *machine);
        if (!core || !machine || !profile ||
            machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
        machine->mad2.mem = core->ram;
        machine->mad2.mem_mask = DCT3_RAM_MASK;
        if (profile->flash_pins.vpp_mask)
            mad2_write(machine, 0, 0x20000u + profile->flash_pins.vpp_port,
                        1, profile->flash_pins.vpp_mask);
        else flash_set_vpp(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, 0, 0);
        if (flash_set_reset(&machine->mad2.flash, core->ram, DCT3_RAM_MASK, 0, 1)) FAIL();
        FlashState saved = machine->mad2.flash;
        /* GUI R rebuilds the board separately from the shared warm-reset
         * helper. Restore persistent chip state through that same seam. */
        mad2_dsp_backend_destroy(&machine->mad2, machine_active_dsp(machine));
        if (machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
        machine_restore_flash_after_reset(machine, &saved);
        machine->mad2.mem = core->ram;
        machine->mad2.mem_mask = DCT3_RAM_MASK;
        if (machine->mad2.flash.vpp || machine->mad2.flash.reset_asserted) FAIL();
        uint32_t addr = profile->mem.flash_base + 0x10000u;
        core->ram[addr] = core->ram[addr + 1u] = 0xff;
        mad2_write(machine, 0, addr, 2, 0x40);
        mad2_write(machine, 0, addr, 2, 0x1234);
        if (machine->mad2.flash.busy || (machine->mad2.flash.sr & 0x18u) != 0x18u ||
            core->ram[addr] != 0xff || core->ram[addr + 1u] != 0xff) FAIL();
        mad2_dsp_backend_destroy(&machine->mad2, machine_active_dsp(machine));
        free(machine);
        dct3_core_destroy(core);
    }
    return 0;
}

static unsigned step_cost(DCT3Core *core, uint32_t pc, int arm, uint32_t op,
                          uint32_t operand)
{
    if (arm) dct3_write32(core, pc, op);
    else dct3_write16(core, pc, (uint16_t)op);
    dct3_core_force_pc_cpsr(core, pc, arm ? 0xd3u : 0xf3u, 0);
    core->cpu.gprs[0] = operand;
    int before = core->cpu.cycles;
    dct3_step(core);
    return (unsigned)(core->cpu.cycles - before);
}

/* M3 wait for a port value to change. Exercise the not-taken exit
 * and the taken backward branch through the real Thumb pipeline. */
static unsigned poll_cost(DCT3Core *core, int half)
{
    uint16_t ops[] = {
        half ? 0x8881 : 0x7bc1, /* ldrh r1,[r0,#4] or ldrb r1,[r0,#15] */
        0x2900, 0xd101, 0x3b01, 0xd1fa   /* cmp, bne exit, subs r3,#1, bne start */
    };
    for (unsigned i = 0; i < sizeof ops / sizeof ops[0]; ++i)
        dct3_write16(core, 0x2200 + i * 2, ops[i]);
    dct3_core_force_pc_cpsr(core, 0x2200, 0xf3u, 0);
    core->cpu.gprs[0] = 0x20000;
    core->cpu.gprs[3] = 100;
    int before = core->cpu.cycles;
    for (int i = 0; i < 5; ++i) dct3_step(core);
    if (core->cpu.gprs[3] != 99 || core->cpu.gprs[ARM_PC] != 0x2202) return 0;
    return (unsigned)(core->cpu.cycles - before);
}

/* M4. Execute real loads from SRAM. Bracket with the reset overlay,
 * a partial BusC write, a control change and a second machine. */
static int test_bus_timing(void)
{
    static const struct {
        const char *board;
        uint32_t control;
        unsigned fetch, thumb[3][3];
    } cases[] = {
        {"8210-r5-sharp", 0x590f6520u, 2, {{5,5,5}, {5,5,5}, {7,7,7}}},
        {"8210-r6-intel", 0x590f6520u, 2, {{5,5,5}, {5,5,5}, {7,7,7}}},
        {"6110-r4-intel", 0x6a0f6120u, 6, {{10,9,10}, {13,9,10}, {19,11,13}}}
    };
    const uint32_t load[2][3] = {
        {0x7801, 0x8801, 0x6801},               /* LDRB/H/word r1, [r0] */
        {0xe5d01000, 0xe1d010b0, 0xe5901000}
    };
    const uint32_t operands[] = {0x2800u, 0x10a00u, 0x200000u};
    DCT3Core *other = dct3_core_create();
    if (!other) FAIL();
    for (unsigned i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        Dct3BoardRequest request = {.id = cases[i].board};
        ModelProfile fit;
        DCT3Core *core = dct3_core_create();
        if (!core || dct3_board_resolve(dct3_board_model(request.id), &request, &fit) ||
            !fit.board.timing || fit.board.product->busc != cases[i].control) FAIL();
        dct3_set_io_range2(core, fit.mem.flash_base, fit.mem.flash_base + fit.mem.flash_size);
        dct3_set_bus_timing(core, fit.board.timing);
        dct3_boot_at(core, fit.mem.boot_entry);
        struct ARMCore *cpu = &core->cpu;
        const uint32_t initial = 0x7f0f00c3u; /* M3.map2 and M8.view */
        if (!core->boot_rom_mapped || core->sram_mapped || core->bus_active ||
            dct3_read32(core, DCT3_BUSC) != initial) FAIL();
        cpu->memory.store8(cpu, 0x40002, (int8_t)(cases[i].control >> 8), NULL);
        if (core->boot_rom_mapped || !core->sram_mapped || core->bus_active ||
            dct3_read32(core, DCT3_BUSC) != (initial | (cases[i].control & 0xff00)) ||
            step_cost(core, 0x2200, 0, load[0][1], 0x2800) != 3) FAIL();
        cpu->memory.store8(cpu, 0x40002, 0x60, NULL);
        if (dct3_read32(core, 0xc0000) != 0x7f0f60c3u || core->bus_active) FAIL();
        cpu->memory.store32(cpu, 0x40000, cases[i].control, NULL);
        if (!core->bus_active || !core->sram_mapped ||
            dct3_read32(core, DCT3_BUSC) != cases[i].control) FAIL();
        if (poll_cost(core, 0) != 7 * cases[i].fetch + 3 ||
            poll_cost(core, 1) != 7 * cases[i].fetch + 5) FAIL();
        for (int a = 0; a < 2; ++a) {
            unsigned fetch = cases[i].fetch << a;
            if (step_cost(core, 0x2200, a, a ? 0xe1a01001u : 0x1c09u, 0) != fetch ||
                step_cost(core, 0x2200, a, a ? 0xeafffffeu : 0xe7feu, 0) != 3 * fetch) FAIL();
            for (unsigned w = 0; w < 3; ++w) {
                unsigned io = fetch + 1u + (2u << w);
                if (step_cost(core, 0x2200, a, load[a][w], 0x20010) != io ||
                    step_cost(core, 0x2200, a, load[a][w], 0xa0004) != io) FAIL();
                for (unsigned r = 0; r < 3; ++r) {
                    unsigned want = cases[i].thumb[w][r] + a * cases[i].fetch;
                    if (step_cost(core, 0x2200, a, load[a][w], operands[r]) != want) FAIL();
                }
            }
        }
        unsigned word = cases[i].thumb[2][0] - cases[i].fetch - 1;
        if (step_cost(core, 0x2200, 0, 0x6001, 0x2800) != cases[i].fetch + word ||
            step_cost(core, 0x2200, 0, 0xc006, 0x2800) != cases[i].fetch + 2 * word ||
            step_cost(core, 0x2200, 0, 0xc806, 0x2800) != cases[i].fetch + 2 * word + 1 ||
            step_cost(core, 0x2200, 0, load[0][2], 0x11a00) != cases[i].thumb[2][1] ||
            step_cost(other, 0x2200, 0, load[0][2], 0x2800) != 3) FAIL();
        /* Only the two NSM-3 specimens exercised identical SRAM and
         * NOR code. Re-enter SRAM after taking the NOR path. */
        if (step_cost(core, 0x220000, 0, load[0][2], 0x2800) != (i < 2 ? 7u : 3u) ||
            core->timed_fetch != (i < 2) || !core->bus_active ||
            step_cost(core, 0x2200, 0, load[0][2], 0x200000) != cases[i].thumb[2][2] ||
            !core->timed_fetch) FAIL();
        cpu->memory.store16(cpu, 0x40000, 0, NULL);
        if (core->bus_active || step_cost(core, 0x2200, 1, load[1][2], 0x2800) != 3) FAIL();
        cpu->memory.store16(cpu, 0x40000, cases[i].control >> 16, NULL);
        if (!core->bus_active) FAIL();
        dct3_set_bus_timing(core, NULL);
        if (core->bus_active || step_cost(core, 0x2200, 1, load[1][2], 0x2800) != 3) FAIL();
        dct3_core_destroy(core);
    }
    dct3_core_destroy(other);
    return 0;
}

/* An edge inside STRH must not appear as a pending compare on the
 * immediately following LDRB. Keep both instructions on the SRAM bus. */
static int test_timer_bus(void)
{
    ModelProfile fit;
    const Dct3BoardRequest board = { .id = "8210-r6-intel" };
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!core || !machine || dct3_board_resolve(model_by_name("8210"), &board, &fit) ||
        machine_init(machine, &fit) != DSP54_IMAGE_RESOLVE_OK) FAIL();
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    dct3_set_io_hooks(core, machine, fit.mem.io_lo, fit.mem.io_hi, mad2_read, mad2_write);
    dct3_set_bus_timing(core, fit.board.timing);
    struct ARMCore *cpu = &core->cpu;
    cpu->memory.store32(cpu, DCT3_BUSC, fit.board.product->busc, NULL);
    if (!core->bus_active) FAIL();
    dct3_write16(core, 0x2200, 0x8001);  /* strh r1,[r0] */
    dct3_write16(core, 0x2202, 0x7813);  /* ldrb r3,[r2] */
    dct3_write16(core, 0x2204, 0x7813);
    dct3_core_force_pc_cpsr(core, 0x2200, 0xf3u, 0);
    cpu->gprs[0] = MMIO_BASE + IO_T0_DEST;
    cpu->gprs[1] = 0;
    cpu->gprs[2] = MMIO_BASE + IO_FIQ_ACT;
    cpu->cycles = MAD2_PULSE - 5;
    machine_tick(machine, cpu->cycles);
    dct3_step(core);
    if (cpu->cycles != MAD2_PULSE + 1 || !machine->mad2.t0.dest_pending) FAIL();
    machine_tick(machine, cpu->cycles);
    dct3_step(core);
    if (machine->mad2.t0.dest_pending || machine->mad2.t0.dest || (cpu->gprs[3] & 16)) FAIL();
    cpu->cycles = 2 * MAD2_PULSE;
    machine_tick(machine, cpu->cycles);
    dct3_step(core);
    if (!(cpu->gprs[3] & 16) || machine->mad2.t0.matches != 1) FAIL();
    /* M6.matrix cases 2 and 6. The FIQ handler sees the condition
     * flags of the following MOVS, with the CPU still in Thumb. */
    machine_tick(machine, cpu->cycles);
    mad2_write(machine, 0, MMIO_BASE + IO_INT_CTRL, 1, 0x4a);
    mad2_write(machine, 0, MMIO_BASE + IO_FIQ_MASK, 1, 0xef);
    dct3_write16(core, 0x2220, 0x7001);  /* strb r1,[r0] */
    dct3_write16(core, 0x2222, 0x2100);  /* movs r1,#0 */
    dct3_core_force_pc_cpsr(core, 0x2220, 0x200000b3u, 0);
    cpu->gprs[0] = MMIO_BASE + IO_INT_CTRL;
    cpu->gprs[1] = 0x49;
    int fiq, irq;
    dct3_step(core);
    machine_tick(machine, cpu->cycles);
    dsp_domain_preempt_poll(machine, 1, 0, &fiq, &irq);
    if (fiq >= 0 || cpu->cpsr.z ||
        mad2_read(machine, 0, MMIO_BASE + IO_INT_CTRL, 1, 0) != 0x49) FAIL();
    machine_tick(machine, cpu->cycles);
    if (mad2_fiq_poll(&machine->mad2) >= 0 ||
        machine_next_event_cycle(machine) > machine->mad2.rtc_mono) FAIL();
    dct3_step(core);
    machine_tick(machine, cpu->cycles);
    dsp_domain_preempt_poll(machine, 1, 0, &fiq, &irq);
    if (fiq != 4 || !cpu->cpsr.z) FAIL();
    ARMRaiseFIQ(cpu);
    if ((uint32_t)cpu->spsr.packed != 0x600000b3u ||
        (uint32_t)cpu->cpsr.packed != 0x600000d1u) FAIL();
    /* A warm reset cancels both the outstanding serial transaction
     * and a second in-flight destination write. */
    mad2_write(machine, 0, MMIO_BASE + IO_GENSIO_START, 1, 0x25);
    mad2_write(machine, 0, MMIO_BASE + IO_GENSIO_CCONT_W, 1, 0x1c);
    if (machine->mad2.gensio.status != GENSIO_TX ||
        machine->mad2.gensio.deadline <= machine->mad2.rtc_mono ||
        machine_next_event_cycle(machine) > machine->mad2.gensio.deadline) FAIL();
    mad2_write(machine, 0, MMIO_BASE + IO_T0_DEST, 2, 17);
    machine->mad2.reset_request = 1;
    if (!machine->mad2.t0.dest_pending ||
        machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        machine->mad2.gensio.status != GENSIO_IDLE || machine->mad2.gensio.deadline ||
        machine->mad2.ccont.have_addr ||
        machine->mad2.t0.dest_pending || machine->mad2.t0.dest != 0xffff) FAIL();
    mad2_dsp_backend_destroy(&machine->mad2, machine_active_dsp(machine));
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

static int test_hpi_views(void)
{
    ModelProfile fit;
    const Dct3BoardRequest board = { .id = "6110-r4-intel" };
    if (dct3_board_resolve(model_by_name("6110"), &board, &fit)) FAIL();
    const ModelProfile *profile = &fit;
    const uint16_t trailer[] = {0, 0};
    const uint32_t lo = DSP_HPI_HOST_BASE + 0xa20u, hi = lo + DSP_HPI_HOST_BYTES;
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!profile || !machine || !core ||
        machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    dct3_set_bus_timing(core, profile->board.timing);
    for (int event = 0; event < 2; ++event) {
        core->cpu.memory.store32(&core->cpu, 0x40000, profile->board.product->busc, NULL);
        if (!core->bus_active) FAIL();
        if (event && machine_attach_dsp_cold_boot(machine, 4, trailer)) FAIL();
        if (machine->dsp_composition != (event ? DSP_COMPOSITION_EVENT : DSP_COMPOSITION_HLE)) FAIL();
        mad2_write(machine, 0, hi, 4, 0xa55a39c6u);
        if (mad2_read(machine, 0, lo, 1, 0) != 0xa5 ||
            mad2_read(machine, 0, lo + 1, 1, 0) != 0x5a) FAIL();
        mad2_write(machine, 0, lo + 3, 1, 0x3d);
        if (mad2_read(machine, 0, hi, 4, 0) != 0xa55a3d3du) FAIL();
        machine->mad2.reset_request = 1;
        if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
            !core->boot_rom_mapped || core->bus_active ||
            core->bus_timing != profile->board.timing ||
            mad2_read(machine, 0, hi, 4, 0) != 0) FAIL();
    }
    mad2_dsp_backend_destroy(&machine->mad2, machine_active_dsp(machine));
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

static int test_event_dsp_warm_reset(void)
{
    const ModelProfile *profile = model_by_name("5110");
    const uint16_t trailer[2] = {0, 0};
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!profile || !core || !machine ||
        machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK ||
        machine_attach_dsp_cold_boot(machine, 4, trailer)) FAIL();
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    const DspOps *ops = machine_active_dsp(machine);
    void *backend = machine->mad2.dsp_backend;
    uint32_t word;
    DspHostServices services = machine_dsp_services(machine);
    if (!ops->write(backend, &services, DSP_HPI_HOST_BASE, 2, 0x1234u) ||
        !ops->read(backend, &services, DSP_HPI_HOST_BASE, 2, 0, &word) ||
        word != 0x1234u) FAIL();
    machine->mad2.reset_request = 1;
    if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        machine_active_dsp(machine) != ops || machine->mad2.dsp_backend != backend ||
        !machine->cobba_rf.radio.independent_ccch) FAIL();
    services = machine_dsp_services(machine);
    if (!ops->read(backend, &services, DSP_HPI_HOST_BASE, 2, 0, &word) ||
        word != 0u) FAIL();
    mad2_dsp_backend_destroy(&machine->mad2, ops);
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

static int test_audio_connector_warm_reset(void)
{
    const ModelProfile *profile = model_by_name("5110");
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!core || !machine || !profile ||
        machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    if (!machine_attach_audio_accessory(machine, DCT3_ACCESSORY_HEADSET) ||
        !machine_set_headset_hook(machine, true)) FAIL();
    machine->mad2.reset_request = 1;
    if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        machine_audio_accessory(machine) != DCT3_ACCESSORY_HEADSET ||
        mad2_accessory_hookdet_high(machine->mad2.audio_accessory) ||
        machine->mad2.ccont.adc[0] != 0 ||
        (machine->mad2.irq_pending & 0x60u)) FAIL();
    mad2_dsp_backend_destroy(&machine->mad2, machine_active_dsp(machine));
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

static int test_board_flash_map(void) {
    static const struct { const char *id; BoardA21 wire; } cases[] = {
        {"3330-r6", BOARD_A21_DIRECT}, {"3350-r6", BOARD_A21_DIRECT},
        {"3395-r6", BOARD_A21_DIRECT}, {"3610-r6", BOARD_A21_DIRECT},
        {"5210-r6-intel", BOARD_A21_DIRECT}, {"5510-r6", BOARD_A21_DIRECT},
        {"7110-r4", BOARD_A21_DIRECT}, {"8855-r6", BOARD_A21_DIRECT},
        {"3410-r6", BOARD_A21_INVERTED}, {"6210-r6-intel", BOARD_A21_INVERTED},
        {"6250-r6", BOARD_A21_INVERTED}, {"5210-legacy", BOARD_A21_LINEAR},
    };
    ModelProfile fit;
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; ++i) {
        Dct3BoardRequest request = { .id = cases[i].id };
        if (dct3_board_resolve(dct3_board_model(request.id), &request, &fit) ||
            dct3_board_a21(&fit.board) != cases[i].wire) FAIL();
        FlashGeometry geo = machine_flash_geometry(&fit);
        int direct = cases[i].wire == BOARD_A21_DIRECT;
        if (geo.direct_a21 != direct || geo.size != 0x400000u) FAIL();
        /* Keep the complete backup in ascending CPU order. The physical
         * lock numbers wrap exactly once on a directly wired socket. */
        unsigned visited = 0;
        for (uint32_t a = 0x200000; a < 0x600000;) {
            FlashSector sector;
            uint32_t offset = (a - 0x200000u) ^ (direct ? 0x200000u : 0);
            unsigned index = offset < 0x3f0000u ? offset >> 16 :
                             63u + ((offset - 0x3f0000u) >> 13);
            if (!flash_sector(&geo, a, &sector) || sector.start != a ||
                sector.offset != offset || sector.index != index ||
                sector.size != (index < 63 ? 65536u : 8192u)) FAIL();
            a += sector.size;
            ++visited;
        }
        if (visited != 71) FAIL();
    }

    const Dct3BoardRequest board = { .id = "5210-r6-intel" };
    if (dct3_board_resolve(model_by_name("5210"), &board, &fit)) FAIL();
    FlashGeometry geo = machine_flash_geometry(&fit);
    FlashState st;
    flash_init(&st, &geo);
    DCT3Core *core = dct3_core_create();
    if (!core || st.command_set != FLASH_COMMAND_C3) FAIL();
    uint8_t *mem = core->ram;
    const uint32_t a = 0x3fe000u, b = 0x400000u;
    memset(mem + a - 1, 0, b - a + 2);
    mem[0x5fe000] = 0x12;
    flash_set_vpp(&st, mem, DCT3_RAM_MASK, 0, 1);
    flash_write(&st, mem, DCT3_RAM_MASK, a, 0x60, 2);
    flash_write(&st, mem, DCT3_RAM_MASK, a, 0xd0, 2);
    flash_write(&st, mem, DCT3_RAM_MASK, a, 0x90, 2);
    if (st.block_lock[70] || !st.block_lock[0] ||
        flash_read(&st, mem, DCT3_RAM_MASK, a + 4, 2, 0xffff) != 0 ||
        flash_read(&st, mem, DCT3_RAM_MASK, b + 4, 2, 0xffff) != 1) FAIL();
    flash_write(&st, mem, DCT3_RAM_MASK, a, 0x20, 2);
    flash_write(&st, mem, DCT3_RAM_MASK, a, 0xd0, 2);
    if (!st.busy) FAIL();
    flash_advance_to(&st, mem, DCT3_RAM_MASK, st.deadline);
    if (st.busy || mem[a - 1] || mem[a] != 0xff || mem[b - 1] != 0xff ||
        mem[b] || mem[0x5fe000] != 0x12) FAIL();
    dct3_core_destroy(core);
    return 0;
}

static int test_external_eeprom_warm_reset(void) {
    const ModelProfile *profile = model_by_name("5110");
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!core || !machine || !profile ||
        machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
    Mad2 *m = &machine->mad2;
    m->mem = core->ram;
    m->mem_mask = DCT3_RAM_MASK;
    m->rtc_mono = 2000;
    m->i2c_eeprom[31] = 0x5a;
    m->i2c.addr = 16;
    m->i2c.program = (SerialEepromPage){
        .base = 16, .valid = 1u << 15, .data = {[15] = 0xab}, .deadline = 2037
    };
    m->reset_request = 1;
    if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        m->i2c.addr != 16 || m->i2c_eeprom[31] != 0x5a ||
        m->rtc_mono || m->i2c.program.deadline != 37) FAIL();
    mad2_timers_tick(m, NULL, 36);
    if (m->i2c_eeprom[31] != 0x5a || m->i2c_eeprom_writes) FAIL();
    mad2_timers_tick(m, NULL, 37);
    if (m->i2c_eeprom[31] != 0xab || m->i2c_eeprom_writes != 1) FAIL();
    m->i2c.active = 1;
    m->i2c.phase = 2;
    m->i2c.program = (SerialEepromPage){
        .base = 16, .valid = 1u << 15, .data = {[15] = 0xc5}
    };
    m->reset_request = 1;
    if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        m->i2c.active || m->i2c.program.valid || m->i2c.program.deadline ||
        m->i2c_eeprom[31] != 0xab || m->i2c_eeprom_writes != 1) FAIL();
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

static int test_c3_warm_reset(void) {
    const ModelProfile *profile = model_by_name("3410");
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!core || !machine || !profile ||
        machine_init(machine, profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    FlashState *st = &machine->mad2.flash;
    uint32_t addr = profile->mem.eeprom_base;
    flash_set_wp(st, 1);
    flash_write(st, core->ram, DCT3_RAM_MASK, addr, 0x60, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, addr, 0x2f, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, addr, 0x60, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, addr, 0xd0, 2);
    flash_write(st, core->ram, DCT3_RAM_MASK, addr, 0x60, 2);
    if (!st->lock_setup) FAIL();
    machine->mad2.reset_request = 1;
    if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        st->command_set != FLASH_COMMAND_C3 || st->lock_setup || !st->wp_high ||
        st->geo.id_device != 0x88c4 || st->reset_asserted ||
        memcmp(&st->geo.protection, &profile->flash_id.protection,
               sizeof st->geo.protection)) FAIL();
    flash_write(st, core->ram, DCT3_RAM_MASK, addr, 0x90, 2);
    if (flash_read(st, core->ram, DCT3_RAM_MASK, addr + 4, 2, 0xffff) != 1) FAIL();
    dct3_refresh_io2_fetch(core);
    dct3_core_force_pc_cpsr(core, (addr + 4) | 1u, 0x3f, 0);
    if (core->cpu.prefetch[0] != 1) FAIL();
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

static int test_sharp_warm_reset(void) {
    ModelProfile profile = *model_by_name("2100");
    profile.flash_id.protection.bytes[1] = 0xff; /* fresh virtual OTP fixture */
    DCT3Core *core = dct3_core_create();
    Dct3Machine *machine = calloc(1, sizeof *machine);
    if (!core || !machine || machine_init(machine, &profile) != DSP54_IMAGE_RESOLVE_OK) FAIL();
    machine->mad2.mem = core->ram;
    machine->mad2.mem_mask = DCT3_RAM_MASK;
    FlashState *st = &machine->mad2.flash;
    uint32_t base = profile.mem.flash_base, block = base + 0x10000;
    mad2_write(machine, 0, 0x20033, 1, 1);
    mad2_write(machine, 0, base, 2, 0xc0);
    mad2_write(machine, 0, base + 0x1ffe, 2, 0x1234);
    machine->mad2.rtc_mono = st->deadline;
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, machine->mad2.rtc_mono);
    mad2_write(machine, 0, base, 2, 0x60);
    mad2_write(machine, 0, block, 2, 0x01);
    machine->mad2.rtc_mono = st->deadline;
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, machine->mad2.rtc_mono);
    mad2_write(machine, 0, base, 2, 0x60);
    mad2_write(machine, 0, base, 2, 0xf1);
    machine->mad2.rtc_mono = st->deadline;
    flash_advance_to(st, core->ram, DCT3_RAM_MASK, machine->mad2.rtc_mono);
    mad2_write(machine, 0, base, 2, 0x60);
    machine->mad2.reset_request = 1;
    if (machine_warm_reset(core, machine, NULL) != MACHINE_WARM_RESET_DONE ||
        st->busy || st->lock_setup || st->cycle || st->vpp || st->reset_asserted) FAIL();
    mad2_write(machine, 0, base, 2, 0x90);
    if (flash_read(st, core->ram, DCT3_RAM_MASK, base + 6u, 2, 0xffff) != 1u ||
        flash_read(st, core->ram, DCT3_RAM_MASK, block + 4u, 2, 0xffff) != 1u ||
        flash_read(st, core->ram, DCT3_RAM_MASK, base + 0x1ffe, 2, 0xffff) != 0x1234u) FAIL();
    machine_active_dsp(machine)->destroy(machine->mad2.dsp_backend);
    free(machine);
    dct3_core_destroy(core);
    return 0;
}

int main(void) {
    if (test_bus_timing()) return 1;
    if (test_timer_bus()) return 1;
    if (test_hpi_views()) return 1;
    if (test_rebuilt_flash_supply()) return 1;
    Dct3Machine machine;
    Dct3Machine *before;
    const ModelProfile *profile = model_by_name("3310");
    DCT3Core *core;
    ResetHookCounts counts = {0};
    MachineWarmResetHooks hooks = { on_new_boot, on_rebind, &counts };
    uint32_t flash_base;
    if (!profile) return 2;
    core = dct3_core_create();
    if (!core) return 2;
    if (machine_init(&machine, profile) != DSP54_IMAGE_RESOLVE_OK) return 2;
    before = (Dct3Machine *)malloc(sizeof(*before));
    if (!before) return 2;
    flash_base = profile->mem.flash_base;
    machine.mad2.mem = core->ram;
    machine.mad2.mem_mask = DCT3_RAM_MASK;
    machine.mad2.sim.present = 1;
    machine.mad2.sim.present_seen = 1;
    machine.mad2.sim.ctrl = 0x81;
    machine.mad2.sim.clk_ctrl = 3;
    machine.mad2.sim.txd_lwm = 0x60;
    machine.mad2.sim.rxd_fl = 4;
    machine.mad2.sim.txd_fl = 4;
    machine.mad2.sim.rx[3] = 0x90;
    machine.mad2.sim.rx_stage[4] = 0x61;
    machine.mad2.sim.rx_stage_head = 2;
    machine.mad2.sim.rx_stage_tail = 7;
    machine.mad2.sim.rx_release_next_cyc = 4567;
    machine.mad2.sim.rx_pace_cyc = 17;
    machine.mad2.sim.tx[0] = 0xA0;
    machine.mad2.sim.tx_len = 1;
    memcpy(machine.mad2.sim.imsi, "505010123456789", 16);
    machine.mad2.sim.card.media.codes[0].pin[0] = '9';
    machine.mad2.sim.card.media.codes[0].enabled = 1;
    machine.mad2.sim.card.media.codes[0].tries = 2;
    machine.mad2.sim.card.media.codes[0].puk_tries = 8;
    machine.mad2.sim.card.session.verified = 1;
    machine.mad2.sim.wwt_threshold_cyc = 12345;
    machine.mad2.sim.wwt_last_active_cyc = 9000;
    machine.mad2.sim.wwt_next_cyc = 12000;
    machine.mad2.sim.uart_int = 0xFF;
    machine.mad2.sim.apdu_len = 3;
    machine.mad2.sim.t0_state = 1;
    machine.mad2.sim.apdu[0] = 0xA0;
    machine.mad2.sim.card.session.ef = 0x6F07;
    machine.mad2.sim.card.session.df = 0x7F20;
    machine.mad2.sim.card.session.pending[0] = 0x62;
    machine.mad2.sim.card.session.pending_len = 1;
    machine.mad2.sim.atr_pending = 1;
    machine.mad2.sim.rx_head = 2;
    machine.mad2.sim.rx_tail = 9;
    machine.mad2.sim.reset_count = 4;
    machine.mad2.sim.apdus = 99;
    machine.mad2.i2c_eeprom[17] = 0xA5;
    machine.mad2.i2c_loaded = 1;
    machine.mad2.i2c_src_file = 1;
    machine.diag.reset_total = 9;
    core->ram[0x100] = 0x6C;
    core->ram[flash_base] = 0x42;
    core->ram[flash_base + 1] = 0x65;
    core->cpu.gprs[0] = 0xABCDEF01u;
    core->last_swi = 0x1234;
    machine.mad2.reset_request = 1;

    /* A selected C54x backend without a live core is rejected before any
     * machine, CPU, RAM, or frontend hook state changes. */
    machine.dsp_selected = &mad2_dsp_c54x;
    machine.mad2.dsp_override = &mad2_dsp_c54x;
    *before = machine;
    if (machine_warm_reset(core, &machine, &hooks) != MACHINE_WARM_RESET_INVALID ||
        memcmp(&machine, before, sizeof machine) || core->ram[0x100] != 0x6C ||
        core->ram[flash_base] != 0x42 || core->last_swi != 0x1234 ||
        core->cpu.gprs[0] != 0xABCDEF01u ||
        counts.new_boot || counts.rebind)
        FAIL();
    machine = *before;
    machine.dsp_selected = NULL;
    machine.mad2.dsp_override = NULL;

    if (machine_warm_reset(core, &machine, &hooks) != MACHINE_WARM_RESET_DONE)
        FAIL();
    if (machine.mad2.reset_request || machine.mad2.sim.uart_int ||
        machine.mad2.sim.apdu_len || machine.mad2.sim.ctrl ||
        machine.mad2.sim.clk_ctrl || machine.mad2.sim.txd_lwm ||
        machine.mad2.sim.rxd_fl || machine.mad2.sim.txd_fl ||
        machine.mad2.sim.rx[3] || machine.mad2.sim.rx_stage[4] ||
        machine.mad2.sim.rx_stage_head || machine.mad2.sim.rx_stage_tail ||
        machine.mad2.sim.rx_release_next_cyc || machine.mad2.sim.tx_len ||
        machine.mad2.sim.tx[0] || machine.mad2.sim.apdu[0] ||
        machine.mad2.sim.card.session.pending[0] || machine.mad2.sim.card.session.pending_len ||
        machine.mad2.sim.atr_pending || core->ram[0x100] ||
        core->ram[flash_base] != 0x42 || machine.mad2.i2c_eeprom[17] != 0xA5 ||
        !machine.mad2.i2c_loaded || !machine.mad2.i2c_src_file ||
        !machine.mad2.sim.present || machine.mad2.sim.present_seen ||
        machine.mad2.sim.rx_pace_cyc != 17 ||
        strcmp(machine.mad2.sim.imsi, "505010123456789") ||
        machine.mad2.sim.card.media.codes[0].pin[0] != '9' || !machine.mad2.sim.card.media.codes[0].enabled ||
        machine.mad2.sim.card.media.codes[0].tries != 2 || machine.mad2.sim.card.media.codes[0].puk_tries != 8 ||
        machine.mad2.sim.card.session.verified ||
        machine.mad2.sim.wwt_threshold_cyc != 12345 ||
        machine.mad2.sim.wwt_last_active_cyc || machine.mad2.sim.wwt_next_cyc ||
        machine.mad2.sim.t0_state || machine.mad2.sim.card.session.ef ||
        machine.mad2.sim.card.session.df != 0x3F00 ||
        machine.mad2.sim.rx_head || machine.mad2.sim.rx_tail ||
        machine.mad2.sim.reset_count != 4 || machine.mad2.sim.apdus != 99 ||
        machine.diag.reset_total != 9 || counts.new_boot != 1 || counts.rebind != 1)
        FAIL();
    if (machine_warm_reset(core, &machine, &hooks) != MACHINE_WARM_RESET_NONE ||
        counts.new_boot != 1 || counts.rebind != 1 ||
        !core->boot_rom_mapped)
        FAIL();
    machine.mad2.reset_request = 1;
    if (machine_warm_reset(core, &machine, &hooks) != MACHINE_WARM_RESET_DONE ||
        machine.mad2.sim.card.media.codes[0].tries != 2 || machine.mad2.sim.card.media.codes[0].puk_tries != 8 ||
        machine.mad2.sim.wwt_threshold_cyc != 12345 ||
        machine.mad2.i2c_eeprom[17] != 0xA5 || machine.diag.reset_total != 9 ||
        counts.new_boot != 2 || counts.rebind != 2)
        return 1;
    /* MAD reset must release the external flash in array mode, including
     * a busy WSM, before the MCU can read the system configuration. */
    uint32_t ee = profile->mem.eeprom_base;
    dct3_write32(core, profile->mem.boot_entry, 0xe3a00042);
    core->ram[ee] = core->ram[ee + 1u] = 0xff;
    mad2_write(&machine, 0, 0x20033, 1, 0x01);
    mad2_write(&machine, 0, ee, 2, 0x40);
    mad2_write(&machine, 0, ee, 2, 0x1234);
    machine.mad2.rtc_mono = 100;
    SimCard replacement;
    if (!sim_init(&replacement, SIM_PROFILE_OPTUS) ||
        !machine_mount_sim(&machine, &replacement, 1) ||
        machine.mad2.sim.insert_cyc != 3900100) FAIL();
    flash_advance_to(&machine.mad2.flash, core->ram, DCT3_RAM_MASK, 100);
    if (machine.mad2.flash.eeprom_generation) FAIL();
    machine.mad2.reset_request = 1;
    if (machine_warm_reset(core, &machine, &hooks) != MACHINE_WARM_RESET_DONE ||
        machine.mad2.flash.busy || machine.mad2.flash.deadline || machine.mad2.flash.mode ||
        machine.mad2.flash.cycle || machine.mad2.rtc_mono || machine.mad2.flash.vpp ||
        machine.mad2.sim.present || machine.mad2.sim.insert_cyc != 3900000 ||
        machine.mad2.sim.card.media.application != SIM_PROFILE_OPTUS ||
        core->ram[ee] || core->ram[ee + 1u] || machine.mad2.flash.programs != 1 ||
        machine.mad2.flash.interrupted_operations != 1 || !machine.mad2.flash.eeprom_generation)
        FAIL();
    if (!core->boot_rom_mapped) FAIL();
    dct3_run(core, 26);
    if (core->boot_rom_mapped || core->cpu.cpsr.t ||
        dct3_reg(core, ARM_PC) != profile->mem.boot_entry + 4u ||
        core->ram[0x40002] != 0x65) FAIL();
    dct3_step(core);
    if (dct3_reg(core, 0) != 0x42) FAIL();
    free(before);
    dct3_core_destroy(core);
    if (test_event_dsp_warm_reset()) return 1;
    if (test_audio_connector_warm_reset()) return 1;
    if (test_board_flash_map()) return 1;
    if (test_external_eeprom_warm_reset()) return 1;
    if (test_c3_warm_reset()) return 1;
    if (test_sharp_warm_reset()) return 1;
    puts("machine warm reset: PASS");
    return 0;
}
