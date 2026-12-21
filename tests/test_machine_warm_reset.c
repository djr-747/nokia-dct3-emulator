#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core/dct3_core.h"
#include "machine/machine.h"
#include "machine/dsp_cold_boot.h"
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
    machine.mad2.reset_request = 1;
    if (machine_warm_reset(core, &machine, &hooks) != MACHINE_WARM_RESET_DONE ||
        machine.mad2.flash.busy || machine.mad2.flash.deadline || machine.mad2.flash.mode ||
        machine.mad2.flash.cycle || machine.mad2.rtc_mono || machine.mad2.flash.vpp ||
        machine.mad2.sim.present || machine.mad2.sim.insert_cyc != 3900000 ||
        machine.mad2.sim.card.media.application != SIM_PROFILE_OPTUS ||
        core->ram[ee] || core->ram[ee + 1u] || machine.mad2.flash.programs != 1 ||
        machine.mad2.flash.interrupted_operations != 1)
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
    if (test_c3_warm_reset()) return 1;
    if (test_sharp_warm_reset()) return 1;
    puts("machine warm reset: PASS");
    return 0;
}
