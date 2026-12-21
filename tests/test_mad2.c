// MAD2 device-model unit tests.
//
// The mad2.c split into per-subsystem TUs (mad2_<sub>.c) made the device model
// directly drivable WITHOUT the mGBA ARM core: build a Mad2 + a real ModelProfile,
// poke registers through each peripheral's entry points, and assert on the result.
// These run in milliseconds and pin per-subsystem behaviour (flash CFI FSM, CCONT
// RTC/ADC, PCD8544 addressing, keypad scan, MBUS FIFO) so a refactor that changes a
// state transition fails HERE with a precise message, long before a boot regression.
//
// Complements the coarse boot golden-master (tools/.. + the regression check): this
// is the fine-grained per-module layer.

#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#ifndef __EMSCRIPTEN__
#include <sys/wait.h>
#include <unistd.h>
#endif

#include "hw/mad2/mad2.h"
#include "machine/machine.h"      // Dct3Machine compat wrapper (Phase 10.5a)
#include "hw/mad2/mmio.h"         // DCT3 clocks/counters, MMIO window + offsets
#include "hw/sim/sim.h"             // sim_* declarations and IO_SIM_* definitions
#include "hw/eeprom/eeprom.h"       // ext_eeprom_* decls
#include "hw/ccont/ccont.h"       // ccont_byte/read, wdt_kick, CcontPorts
#include "hw/cobba/cobba_audio.h"
#include "hw/display/display.h"     // lcd_command/data (opaque DisplayState)
#include "hw/flash/flash.h"           // flash_read/write (opaque FlashState)
#include "hw/mbus/mbus.h"         // mbus_rx_*, mbus_tx_out_pop (opaque MbusState)
#include "hw/keypad/keypad.h"     // kbd_cols, mad2_keypad_irq (opaque KeypadState)
#include "mad2/cobba.h"
#include "host/audio.h"        // emu_audio_render — unified buzzer PCM mixer
#include "models/model.h"          // model_by_name
#include "dsp/c54x/dsp54_bridge_internal.h" // Dsp54BridgeCtx for the legacy-cursor probe
#include "dsp/c54x/dsp54_bridge_diag.h"
#include "dsp54_test_device.h"
#include "harness/diagnostics/dsp54_diag_edge_io.h"
#include "services/eeprom_provision.h"

static int g_pass, g_fail;
#define CHECK(desc, cond) do { if (cond) { g_pass++; } \
    else { g_fail++; printf("  FAIL %s\n", desc); } } while (0)
#define CHECK_EQ(desc, got, want) do { \
    uint64_t G=(uint64_t)(got), W=(uint64_t)(want); \
    if (G==W) { g_pass++; } \
    else { g_fail++; printf("  FAIL %-44s got=0x%llX want=0x%llX\n", desc, \
            (unsigned long long)G, (unsigned long long)W); } } while (0)

// --- shared test fixture ----------------------------------------------------
#define TEST_RAM_SIZE 0x00400000u          // 4 MiB (covers 3310 flash + eeprom @0x3D0000)
// Bus entry points take the owning machine as ctx (10A-5): the standalone
// fixture device lives inside this test machine; g_m still names the Mad2.
static Dct3Machine g_tm;
#define g_m (g_tm.mad2)
static uint8_t* g_mem;
static Dct3Machine g_mach;
// Machine-owned fixtures (slice 3.4): cobba-touching tests construct the
// whole handset so cobba_rf (machine-owned) is initialized with it.
static const ModelProfile* machine_fixture(void) {
    const ModelProfile* prof = model_by_name("3310");
    if (!prof) { printf("  FATAL: model_by_name(3310) returned NULL\n"); exit(2); }
    machine_init(&g_mach, prof);
    if (!g_mem) g_mem = calloc(1, TEST_RAM_SIZE);
    memset(g_mem, 0, TEST_RAM_SIZE);
    g_mach.mad2.mem      = g_mem;
    g_mach.mad2.mem_mask = TEST_RAM_SIZE - 1u;
    return prof;
}

// Fresh device on the 3310 profile, RAM-backed. mad2_init memsets + sets the boot
// defaults (adc, masks, recovery policy, ...); bind RAM, then supply flash Vpp.
static const ModelProfile* fixture(void) {
    const ModelProfile* prof = model_by_name("3310");
    if (!prof) { printf("  FATAL: model_by_name(3310) returned NULL\n"); exit(2); }
    mad2_init(&g_m, prof);
    // Bus dispatch reads the machine-owned selection (10A-6): resolve it the
    // same way machine_init() would so the legacy-init fixture behaves identically.
    g_tm.dsp_selected = machine_select_dsp(prof);
    if (!g_mem) g_mem = calloc(1, TEST_RAM_SIZE);
    memset(g_mem, 0, TEST_RAM_SIZE);
    g_m.mem      = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x33, 1, 0x01);
    return prof;
}

// CCONT is a two-byte transaction: an address byte (reg# in bits 7:3) then a value.
static CcontPorts test_ports(void) {
    CcontPorts p = { &g_m.irq_pending, &g_m.power_off, &g_m.clk_gates, &g_m.verbose,
                     g_m.cur_io_pc, g_m.dsp_steps };
    return p;
}
static void ccont_sel(uint8_t reg) {
    CcontPorts p = test_ports();
    ccont_byte(&g_m.ccont, &g_m.rtc, &g_m.wdt, g_m.rtc_mono, &p, (uint8_t)(reg << 3));
}
static void ccont_write_reg(uint8_t reg, uint8_t v) { ccont_sel(reg); CcontPorts p = test_ports(); ccont_byte(&g_m.ccont, &g_m.rtc, &g_m.wdt, g_m.rtc_mono, &p, v); }
static uint8_t ccont_read_reg(uint8_t reg)    { ccont_sel(reg); return ccont_read(&g_m.ccont, &g_m.rtc, g_m.rtc_mono, g_m.model->adc_route, g_m.cur_io_pc, &g_m.verbose); }

static void test_reset_request_is_fail_closed(void) {
    printf("[reset] firmware request cannot be host-recovered\n");
    fixture();
    memset(&g_tm.diag, 0, sizeof g_tm.diag);
    g_tm.diag.recover_enabled = 1;
    g_tm.diag.recover_reasons[6] = 1;
    g_tm.diag.recover_pop[6] = 2;
    g_tm.diag.reboot_entry_seen = 1;
    g_tm.diag.reboot_entry_reason = 6;
    g_tm.diag.reboot_entry_lr = 0x00201235u;
    g_tm.diag.reboot_entry_cpsr = 0x60000030u;
    g_m.fw.reboot_reason = 0x100u;
    g_mem[0x100] = 6;

    mad2_write(&g_tm, 0, MMIO_BASE + 0x01, 1, 0x04);
    CHECK("reset request latches even when recovery is enabled", g_m.reset_request);
    CHECK_EQ("reset reason retained", g_tm.diag.reset_last_reason, 6);
    CHECK_EQ("reboot-entry PC retained as diagnostics", g_tm.diag.reset_last_pc, 0x00201235u);
    CHECK_EQ("reboot-entry CPSR retained as diagnostics", g_tm.diag.reset_last_cpsr, 0x60000030u);
    CHECK("late catch does not arm PC recovery", !g_tm.diag.recover_pending);
    CHECK_EQ("late catch does not increment recovered count", g_tm.diag.reset_recovered, 0);
    CHECK("early intercept is inert", !mad2_intercept_panic_early(&g_tm, 6, 0x1234u,
          0x60000030u, 0x2345u, 0x3456u, "test"));
    CHECK("early intercept cannot arm recovery", !g_tm.diag.recover_pending);

    mad2_write(&g_tm, 0, MMIO_BASE + 0x01, 1, 0x04);
    CHECK_EQ("repeated asserted reset write is idempotent", g_tm.diag.reset_total, 1);
    CHECK("repeated reset request remains latched", g_m.reset_request);

    mad2_write(&g_tm, 0, MMIO_BASE + 0x01, 1, 0x00);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x01, 1, 0x04);
    CHECK_EQ("later rising reset edge is counted", g_tm.diag.reset_total, 2);
    CHECK("later rising reset edge remains latched", g_m.reset_request);
}

// --- Flash: Intel/Sharp CFI command FSM -------------------------------------
static void test_flash(void) {
    printf("[flash] Intel/Sharp CFI command FSM\n");
    const ModelProfile* p = fixture();
    uint32_t ee = p->mem.eeprom_base;            // 0x3D0000 — the FFS/EEPROM partition
    uint32_t idbase = p->mem.flash_base;

    // read-ID (0x90): mfr=Intel 0x0089 @offset0, device 0x8890 @offset2 (the 3410's
    // flash-chip detector requires this or it installs a no-op driver).
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, idbase, 0x90, 2);
    CHECK_EQ("read-id mfr",    flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, idbase + 0, 2, 0), 0x0089);
    CHECK_EQ("read-id device", flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, idbase + 2, 2, 0), 0x8890);
    CHECK_EQ("read-id mfr byte high at even offset", flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, idbase + 0, 1, 0), 0x00);
    CHECK_EQ("read-id mfr byte low at odd offset",  flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, idbase + 1, 1, 0), 0x89);
    CHECK_EQ("read-id device byte high at even offset", flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, idbase + 2, 1, 0), 0x88);
    CHECK_EQ("read-id device byte low at odd offset",  flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, idbase + 3, 1, 0), 0x90);
    FlashState zero_base_flash = g_m.flash;
    zero_base_flash.geo.base = 0;
    zero_base_flash.geo.size = 0; /* legacy fixture has no mapped geometry */
    CHECK_EQ("zero-base read-id mfr odd byte", flash_read(&zero_base_flash, g_m.mem,
              g_m.mem_mask, idbase + 1, 1, 0), 0x89);
    CHECK_EQ("zero-base read-id device odd byte", flash_read(&zero_base_flash, g_m.mem,
              g_m.mem_mask, idbase + 3, 1, 0), 0x90);

    // The curated 2100 profile carries Sharp LRS13A11 JEDEC and PR state; the
    // existing 3310 remains on the shared Intel fallback.
    const ModelProfile* p2100 = model_by_name("2100");
    CHECK("2100 profile available", p2100 != NULL);
    if (p2100) {
        machine_init(&g_mach, p2100);
        g_mach.mad2.mem = g_mem;
        g_mach.mad2.mem_mask = TEST_RAM_SIZE - 1u;
        uint32_t fbase = p2100->mem.flash_base;
        flash_write(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask, fbase, 0x90, 2);
        CHECK_EQ("2100 read-id manufacturer", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase, 2, 0), 0x00B0);
        CHECK_EQ("2100 read-id device", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 2, 2, 0), 0x00EA);
        CHECK_EQ("2100 manufacturer byte high at even offset", flash_read(&g_mach.mad2.flash,
                  g_mem, g_mach.mad2.mem_mask, fbase, 1, 0), 0x00);
        CHECK_EQ("2100 manufacturer byte low at odd offset", flash_read(&g_mach.mad2.flash,
                  g_mem, g_mach.mad2.mem_mask, fbase + 1, 1, 0), 0xB0);
        CHECK_EQ("2100 device byte high at even offset", flash_read(&g_mach.mad2.flash,
                  g_mem, g_mach.mad2.mem_mask, fbase + 2, 1, 0), 0x00);
        CHECK_EQ("2100 device byte low at odd offset", flash_read(&g_mach.mad2.flash,
                  g_mem, g_mach.mad2.mem_mask, fbase + 3, 1, 0), 0xEA);
        CHECK_EQ("2100 PR lock at byte offset 0x100",
                 flash_read(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask,
                            fbase + 0x100, 2, 0), 0xFFFD);
        CHECK_EQ("2100 PR factory word 0x81 explicit default",
                 flash_read(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask,
                            fbase + 0x102, 2, 0), 0xFFFF);
        CHECK_EQ("2100 PR factory word 0x84 explicit default",
                 flash_read(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask,
                            fbase + 0x108, 2, 0), 0xFFFF);
        CHECK_EQ("2100 PR user word 0x85", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 0x10A, 2, 0), 0x4901);
        CHECK_EQ("2100 PR user word 0x86", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 0x10C, 2, 0), 0x5420);
        CHECK_EQ("2100 PR user word 0x87", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 0x10E, 2, 0), 0x2100);
        CHECK_EQ("2100 PR user word 0x88", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 0x110, 2, 0), 0x01FF);
        CHECK_EQ("2100 PR byte high at even offset", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 0x10A, 1, 0), 0x49);
        CHECK_EQ("2100 PR byte low at odd offset", flash_read(&g_mach.mad2.flash, g_mem,
                  g_mach.mad2.mem_mask, fbase + 0x10B, 1, 0), 0x01);
        CHECK_EQ("2100 unspecified ID offset does not alias PR",
                 flash_read(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask,
                            fbase + 0x8, 2, 0x1234), 0xffff);

        // C0 protection setup consumes the next write as a PR access, never as
        // a RAM-array word program. This profile's user segment is pre-locked.
        mad2_write(&g_mach, 0, MMIO_BASE + 0x33, 1, 0x01);
        uint8_t before = g_mem[(fbase + 0x10A) & g_mach.mad2.mem_mask];
        flash_write(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask, fbase, 0xC0, 2);
        flash_write(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask,
                    fbase + 0x10A, 0x0000, 2);
        uint32_t pr_status = flash_read(&g_mach.mad2.flash, g_mem,
                                        g_mach.mad2.mem_mask, fbase, 2, 0);
        CHECK_EQ("2100 locked PR write sets SR.1|SR.4",
                 pr_status & 0x12u, 0x12u);
        CHECK_EQ("2100 C0 write leaves backing array unchanged",
                 g_mem[(fbase + 0x10A) & g_mach.mad2.mem_mask], before);
        flash_write(&g_mach.mad2.flash, g_mem, g_mach.mad2.mem_mask, fbase, 0xFF, 2);

        // Exercise the writable path on a private state copy before its PR-LOCK
        // bit is set: OTP clears 1->0, then FFFDh permanently locks user words.
        FlashState otp_test = g_mach.mad2.flash;
        otp_test.geo.protection.bytes[1] = 0xFF;
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 0xC0, 2);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase + 0x10A, 0x4801, 2);
        flash_advance_to(&otp_test, g_mem, g_mach.mad2.mem_mask, otp_test.deadline);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 0x90, 2);
        CHECK_EQ("2100 C0 OTP programming clears bits only",
                 flash_read(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase + 0x10A, 2, 0),
                 0x4801);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 0xC0, 2);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase + 0x100, 0xFFFD, 2);
        flash_advance_to(&otp_test, g_mem, g_mach.mad2.mem_mask, otp_test.deadline);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 0x90, 2);
        CHECK_EQ("2100 C0 FFFDh locks PR user segment",
                 flash_read(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase + 0x100, 2, 0),
                 0xFFFD);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 0xC0, 2);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase + 0x10A, 0x0000, 2);
        uint32_t locked_status = flash_read(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 2, 0);
        CHECK_EQ("2100 reprogram after FFFDh lock reports SR.1|SR.4",
                 locked_status & 0x12u, 0x12u);
        flash_write(&otp_test, g_mem, g_mach.mad2.mem_mask, fbase, 0xFF, 2);
    }
    // read-array reset (0xFF): reads return the array (ram_value) again.
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0xFF, 2);
    CHECK_EQ("read-array passthrough", flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, ee + 0, 2, 0xBEEF), 0xBEEF);

    // program: NOR can only clear 1->0, big-endian, with the fixture's Vpp supply.
    g_m.mem[ee & g_m.mem_mask] = 0xFF;
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0x40, 1);              // program-setup
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0x0F, 1);              // data
    CHECK_EQ("pending program leaves array", g_m.mem[ee & g_m.mem_mask], 0xFF);
    CHECK_EQ("program counted", g_m.flash.programs, 1);
    // Polls observe busy until the guest-time deadline is reached.
    CHECK("busy poll 1 not-ready", (flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, ee + 1, 1, 0) & 0x80) == 0);
    CHECK("busy poll 2 not-ready", (flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, ee + 1, 1, 0) & 0x80) == 0);
    CHECK("third poll still busy", (flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, ee + 1, 1, 0) & 0x80) == 0);
    flash_advance_to(&g_m.flash, g_m.mem, g_m.mem_mask, g_m.flash.deadline);
    CHECK_EQ("completed program ANDs", g_m.mem[ee & g_m.mem_mask], 0x0F);
    CHECK("deadline ready (SR.7)", (flash_read(&g_m.flash, g_m.mem, g_m.mem_mask, ee + 1, 1, 0) & 0x80) == 0x80);

    // Vpp gate: with Vpp off a program FAILS (SR.3 set) and the array is unchanged.
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0xFF, 1);
    g_m.mem[ee & g_m.mem_mask] = 0xFF;
    g_m.flash.vpp = 0; g_m.flash.sr = 0;
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0x40, 1);
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0x00, 1);
    CHECK_EQ("Vpp-off array unchanged", g_m.mem[ee & g_m.mem_mask], 0xFF);
    CHECK("Vpp-off sets SR.3", (g_m.flash.sr & 0x08) != 0);
    g_m.flash.vpp = 1;

    // erase: 0x20 setup + 0xD0 confirm wipes the 64 KB block to 0xFF.
    g_m.mem[ee & g_m.mem_mask] = 0x00;
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0x20, 1);
    flash_write(&g_m.flash, g_m.mem, g_m.mem_mask, ee, 0xD0, 1);
    CHECK_EQ("pending erase leaves array", g_m.mem[ee & g_m.mem_mask], 0);
    flash_advance_to(&g_m.flash, g_m.mem, g_m.mem_mask, g_m.flash.deadline);
    CHECK_EQ("erase -> 0xFF", g_m.mem[ee & g_m.mem_mask], 0xFF);
    // (the web-only EEPROM write-block gate was removed 2026-06-19 — it dropped the
    // firmware's FFS init writes; flash now always programs, matching native/HW.)

    // Drive the ordinary bus/scheduler entry points without a status read.
    fixture();
    g_m.mem[ee & g_m.mem_mask] = 0xff;
    mad2_write(&g_tm, 0, ee, 1, 0x40);
    mad2_write(&g_tm, 0, ee, 1, 0x5a);
    uint32_t due = (uint32_t)g_m.flash.deadline;
    CHECK("pending WSM participates in idle deadline", mad2_next_event_cycle(&g_m, NULL) <= due);
    mad2_timers_tick(&g_m, NULL, due - 1u);
    CHECK_EQ("scheduler before completion", g_m.mem[ee & g_m.mem_mask], 0xff);
    mad2_timers_tick(&g_m, NULL, due);
    CHECK_EQ("scheduler completes without polling", g_m.mem[ee & g_m.mem_mask], 0x5a);
}

static void test_flash_board_pins(void) {
    printf("[flash] board Vpp control\n");
    const ModelProfile *p = fixture();
    uint32_t addr = p->mem.eeprom_base;
    g_mem[addr] = g_mem[addr + 1u] = 0xff;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x33, 1, 0x02);
    mad2_write(&g_tm, 0, addr, 2, 0x40);
    mad2_write(&g_tm, 0, addr, 2, 0x1234);
    CHECK("LED bit cannot supply flash Vpp", !g_m.flash.busy && !g_m.flash.programs);
    CHECK_EQ("board Vpp low reports voltage/program errors", g_m.flash.sr & 0x18u, 0x18u);
    mad2_write(&g_tm, 0, addr, 2, 0x50);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x33, 1, 0x03);
    mad2_write(&g_tm, 0, addr, 2, 0x40);
    mad2_write(&g_tm, 0, addr, 2, 0x1234);
    CHECK("board Vpp high admits program", g_m.flash.busy && g_m.flash.programs == 1u);
    g_m.rtc_mono = g_m.flash.deadline;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x33, 1, 0x02);
    CHECK_EQ("deadline completion precedes same-time voltage fall", g_mem[addr], 0x12u);
    CHECK("voltage fall leaves completed program ready", !g_m.flash.busy && !g_m.flash.vpp);
}

// --- CCONT: power/RTC/ADC controller ----------------------------------------
static void test_ccont(void) {
    printf("[ccont] power/RTC/ADC + watchdog\n");
    unsetenv("RTC_SYSTEM_TIME");
    unsetenv("RTC_SYSTEM_TIME_SECONDS");
    fixture();
    CHECK_EQ("RTC host-time init defaults off", g_m.rtc.base_sec, 0);

    setenv("RTC_SYSTEM_TIME", "1", 1);
    setenv("RTC_SYSTEM_TIME_SECONDS", "45296", 1); // 12:34:56, deterministic host-time fixture
    fixture();
    CHECK_EQ("RTC host-time opt-in sets local time", g_m.rtc.base_sec, 45296);
    CHECK_EQ("host RTC phases next minute carry", g_m.rtc.min_next, 4ull * DCT3_ARM_HZ);
    unsetenv("RTC_SYSTEM_TIME");
    unsetenv("RTC_SYSTEM_TIME_SECONDS");
    fixture();

    // chip-ID self-test: reg3 high bits must satisfy (v & 0xFC) == 0xB0 or boot
    // shows CONTACT SERVICE.
    CHECK_EQ("reg3 chip-ID & 0xFC", ccont_read_reg(0x03) & 0xFC, 0xB0);

    // ADC: reg0 enables A/D + selects a channel; reg2 returns that channel's value.
    ccont_write_reg(0x00, 0x08 | (2u << 4));      // enable + channel 2 (Vbatt)
    CHECK_EQ("ADC ch2 low byte matches the pack voltage",
             ccont_read_reg(0x02), g_m.model->battery.vbatt & 0xFFu);

    CHECK_EQ("headset absent defaults to open-circuit ADC", g_m.ccont.adc[0], 0x03FF);
    mad2_set_headset(&g_m, 1);
    CHECK_EQ("headset connected pulls accessory ADC low", g_m.ccont.adc[0], 0x0000);
    mad2_set_headset(&g_m, 0);
    CHECK_EQ("headset disconnect restores open-circuit ADC", g_m.ccont.adc[0], 0x03FF);

    // RTC per-counter write: writing the DAY counter must NOT zero the minute (the
    // clock-freeze bug — independent free-running counters + sub-second phase).
    ccont_write_reg(0x08, 45);                     // minute = 45
    ccont_write_reg(0x0A, 0);                      // day reset = 0
    CHECK_EQ("minute survives day-reset", ccont_read_reg(0x08), 45);

    // The counters must actually free-run, and RTC-MIN must be phased to the
    // programmed seconds rollover rather than to emulator power-on time.
    ccont_write_reg(0x07, 30);                     // next minute carry in 30 seconds
    CHECK_EQ("RTC-MIN aligns to seconds rollover", g_m.rtc.min_next,
             30ull * DCT3_ARM_HZ);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), DCT3_ARM_HZ);            // one second elapsed
    CHECK_EQ("RTC seconds advance", ccont_read_reg(0x07) & 0x3F, 31);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 30u * DCT3_ARM_HZ - 1u);
    CHECK("RTC-MIN not early", (g_m.ccont.int_lines & 0x20u) == 0);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 30u * DCT3_ARM_HZ);
    CHECK("RTC-MIN fires on seconds rollover", (g_m.ccont.int_lines & 0x20u) != 0);
    ccont_write_reg(0x0E, 0x20);                   // acknowledge the first carry
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 90u * DCT3_ARM_HZ - 1u);
    CHECK("next RTC-MIN retains phase", (g_m.ccont.int_lines & 0x20u) == 0);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 90u * DCT3_ARM_HZ);
    CHECK("next RTC-MIN fires one minute later", (g_m.ccont.int_lines & 0x20u) != 0);

    // A seconds write reloads the counter divider as well as the visible value.
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 90u * DCT3_ARM_HZ + DCT3_ARM_HZ / 2u);
    ccont_write_reg(0x07, 17);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 91u * DCT3_ARM_HZ + DCT3_ARM_HZ / 2u - 1u);
    CHECK_EQ("seconds load restarts divider", ccont_read_reg(0x07) & 0x3F, 17);
    mad2_timers_tick(&g_m, mad2_active_dsp(&g_m), 91u * DCT3_ARM_HZ + DCT3_ARM_HZ / 2u);
    CHECK_EQ("loaded seconds advance after full second", ccont_read_reg(0x07) & 0x3F, 18);

    // RTC-ready is a read status bit; the wall-clock setter refuses to program
    // minute/hour unless it is present. Hour bit7 is the self-clearing load strobe.
    CHECK("RTC seconds reports ready", (ccont_read_reg(0x07) & 0x80u) != 0);
    ccont_write_reg(0x0B, 0);
    ccont_write_reg(0x0C, 0x80u | 22u);
    CHECK_EQ("RTC load pair sets hour", ccont_read_reg(0x09), 22);
    CHECK_EQ("RTC load pair sets minute", ccont_read_reg(0x08), 0);
    CHECK_EQ("RTC hour load strobe self-clears", ccont_read_reg(0x0C), 22);

    // reg5 = 0x00 is ccont_poweroff (clean shutdown), not a kick.
    ccont_write_reg(0x05, 0x00);
    CHECK("reg5=0 -> power_off", g_m.power_off == 1);

    // watchdog kick table: 0x3F disables (pauses starvation), 0x31 re-arms.
    wdt_kick(&g_m.wdt, g_m.rtc_mono, 0x3F, 0); CHECK("wdt 0x3F disables", g_m.wdt.disabled == 1);
    wdt_kick(&g_m.wdt, g_m.rtc_mono, 0x31, 0); CHECK("wdt 0x31 re-arms",  g_m.wdt.disabled == 0);
    CHECK_EQ("wdt window = value * ARM_HZ", g_m.wdt.window_cyc, 0x31ull * DCT3_ARM_HZ);
}

// --- PCD8544 LCD controller -------------------------------------------------
static void test_lcd(void) {
    printf("[lcd] PCD8544 controller + framebuffer\n");
    const ModelProfile* p = fixture();
    int w = p->lcd.width, banks = p->lcd.banks;

    lcd_command(&g_m.display, 0x20);                       // function-set: basic (H=0,V=0)
    lcd_command(&g_m.display, 0x0C);                       // display control: D=1,E=0 -> normal
    CHECK_EQ("display mode normal", g_m.display.mode, 2);

    // set-Y bank: the 4-bit mask must NOT alias bank 8 to bank 0 (top-row flicker
    // bug). Bank 8 clamps to banks-1, it does not wrap to 0.
    lcd_command(&g_m.display, 0x48);                       // set-Y bank 8
    CHECK_EQ("bank-8 clamps (no alias)", g_m.display.y, banks - 1);

    // set-X col: clamps to width-1.
    lcd_command(&g_m.display, 0x80 | 90);                  // col 90 (> width 84)
    CHECK_EQ("col clamps to width-1", g_m.display.x, w - 1);

    // data write + horizontal auto-advance.
    lcd_command(&g_m.display, 0x40);                       // y = 0
    lcd_command(&g_m.display, 0x80);                       // x = 0
    lcd_data(&g_m.display, 0xAB);
    CHECK_EQ("fb[0] stored", g_m.display.fb[0], 0xAB);
    CHECK_EQ("x auto-advanced", g_m.display.x, 1);

    // px() applies the display transform: blank mode -> nothing lit.
    lcd_command(&g_m.display, 0x08);                       // display blank (D=0,E=0)
    CHECK_EQ("blank mode", g_m.display.mode, 0);
}

// --- Keypad matrix ----------------------------------------------------------
static void test_keypad(void) {
    printf("[keypad] matrix scan + IRQ\n");
    fixture();
    // idle: columns active-low, nothing pressed -> 0x1F.
    CHECK_EQ("idle cols", kbd_cols(&g_m.keypad), 0x1F);
    // press col0 on row0: that column reads low (3310 drives all rows).
    g_m.keypad.norm_cols[0] = 0x01;
    CHECK_EQ("col0 pressed", kbd_cols(&g_m.keypad), 0x1E);
    // a keypad edge raises IRQ0.
    g_m.irq_pending = 0;
    mad2_keypad_irq(&g_m.keypad, g_m.mem, g_m.mem_mask,
                    g_m.model ? g_m.model->mem.mmio_base : 0, &g_m.irq_pending);
    CHECK("keypad raises IRQ0", (g_m.irq_pending & 0x01) != 0);
}

static void test_7110_slide(void) {
    machine_init(&g_tm, model_by_name("7110"));
    const uint32_t genio = MMIO_BASE + 0xF1;
    CHECK_EQ("closed reed reads high", mad2_read(&g_tm, 0, genio, 1, 0x02), 0x82);
    g_m.irq_pending = 0;
    machine_slide_set(&g_tm, 1);
    CHECK_EQ("open reed reads low; roller bit retained", mad2_read(&g_tm, 0, genio, 1, 0x82), 0x02);
    CHECK_EQ("opening raises IRQ7", g_m.irq_pending, 0x80);
    CHECK_EQ("7110 leaves keypad cover interrupt latch clear", g_m.keypad.cover_int_pending, 0);
    g_m.irq_pending = 0;
    machine_slide_set(&g_tm, 1);
    CHECK_EQ("unchanged reed position raises no IRQ", g_m.irq_pending, 0);
    machine_slide_set(&g_tm, 0);
    CHECK_EQ("closing raises IRQ7", g_m.irq_pending, 0x80);
    CHECK_EQ("closing restores high reed level", mad2_read(&g_tm, 0, genio, 1, 0x02), 0x82);
}

static void test_8810_slide(void) {
    fixture();
    machine_init(&g_tm, model_by_name("8810"));
    g_m.mem = g_mem;
    g_m.mem_mask = TEST_RAM_SIZE - 1u;
    const uint32_t level = MMIO_BASE + 0x31u;
    const uint32_t source = MMIO_BASE + 0x1Fu;
    const uint32_t mask = MMIO_BASE + 0x26u;
    const uint32_t polarity = MMIO_BASE + 0x27u;

    CHECK_EQ("closed 8810 slide reads low", mad2_read(&g_tm, 0, level, 1, 0x1F), 0x1E);
    g_m.mem[mask] = 1;
    machine_slide_set(&g_tm, 1);
    CHECK_EQ("masked 8810 slide still reads high", mad2_read(&g_tm, 0, level, 1, 0x1E), 0x1F);
    CHECK_EQ("masked 8810 slide edge raises no IRQ", g_m.irq_pending, 0);
    g_m.mem[mask] = 0;
    machine_slide_set(&g_tm, 0);
    CHECK_EQ("8810 falling edge waits for firmware re-arm", g_m.irq_pending, 0);
    g_m.keypad.src34 = 0x10;
    machine_slide_set(&g_tm, 1);
    CHECK_EQ("8810 rising edge raises shared IRQ0", g_m.irq_pending, 1);
    CHECK_EQ("8810 slide latches its own IRQ source", mad2_read(&g_tm, 0, source, 1, 0xA0), 0xA1);
    CHECK_EQ("8810 slide preserves matrix IRQ source", mad2_read(&g_tm, 0, MMIO_BASE + 0x34u, 1, 0), 0x10);
    mad2_write(&g_tm, 0, mask, 1, 1);
    CHECK_EQ("8810 mask write consumes slide source", mad2_read(&g_tm, 0, source, 1, 0xA0), 0xA0);
    g_m.irq_pending = 0;
    g_m.mem[polarity] = 1;
    machine_slide_set(&g_tm, 0);
    CHECK_EQ("8810 re-armed closing edge raises IRQ0", g_m.irq_pending, 1);
    CHECK_EQ("8810 closing edge latches slide source", mad2_read(&g_tm, 0, source, 1, 0), 1);
}

static uint8_t fixture_cobba_pdata(const void *ctx) {
    return (uint8_t)*(const uint16_t *)ctx;
}

static void test_cobba_backlight(void) {
    static const DspOps dsp = { .cobba_pdata = fixture_cobba_pdata };
    uint16_t pdata = 0x04;
    machine_init(&g_tm, model_by_name("3210"));
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = &pdata;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x20, 1, 0x40);
    CHECK_EQ("3210 GPIO write leaves COBBA backlight off", emu_led_bits(&g_tm), 0);
    pdata = 0x06;
    CHECK_EQ("3210 PData1 drives LCD", emu_led_bits(&g_tm), 1);
    pdata = 0x0C;
    CHECK_EQ("3210 PData3 drives keypad", emu_led_bits(&g_tm), 2);

    g_m.dsp_backend = NULL;
    machine_init(&g_tm, model_by_name("7110"));
    g_tm.dsp_selected = &dsp;
    g_m.dsp_backend = &pdata;
    CHECK_EQ("7110 PData3 drives common backlight", emu_led_bits(&g_tm), 3);
    pdata = 0x06;
    CHECK_EQ("7110 PData1 drives common backlight", emu_led_bits(&g_tm), 3);
    pdata = 0x0E;
    CHECK_EQ("7110 both COBBA outputs active", emu_led_bits(&g_tm), 3);
    g_m.dsp_backend = NULL;
}

// --- MBUS receive FIFO ------------------------------------------------------
static void test_mbus(void) {
    printf("[mbus] receive FIFO\n");
    fixture();
    CHECK_EQ("empty count", mbus_rx_count(&g_m.mbus), 0);
    CHECK_EQ("empty reads 0xFF (idle line)", mbus_rx_pop(&g_m.mbus, &g_m.fiq_pending), 0xFF);
    g_m.mbus.rx[0] = 0xAB; g_m.mbus.rx[1] = 0xCD;
    g_m.mbus.rx_head = 0; g_m.mbus.rx_tail = 2;
    CHECK_EQ("count after fill", mbus_rx_count(&g_m.mbus), 2);
    CHECK_EQ("pop 1", mbus_rx_pop(&g_m.mbus, &g_m.fiq_pending), 0xAB);
    CHECK_EQ("pop 2", mbus_rx_pop(&g_m.mbus, &g_m.fiq_pending), 0xCD);
    CHECK_EQ("drained reads 0xFF", mbus_rx_pop(&g_m.mbus, &g_m.fiq_pending), 0xFF);
}

// --- Model profile HAL data -------------------------------
// Capability query + period-correct LED colours: profile DATA, so pin it here —
// a profile edit that drops a key or a colour shows up as a test failure.
static void test_profile_hal(void) {
    printf("[profile] key capabilities + LED colours\n");
    const ModelProfile* p3310 = model_by_name("3310");
    const ModelProfile* p8250 = model_by_name("8250");
    const ModelProfile* p5210 = model_by_name("5210");
    CHECK_EQ("3310 has soft1 (Menu)", model_key_present(p3310, KK_SOFT1), 1);
    CHECK_EQ("3310 has no SEND (Family B)", model_key_present(p3310, KK_SEND), 0);
    CHECK_EQ("3310 has no volume", model_key_present(p3310, KK_VOLUP), 0);
    CHECK_EQ("8250 has SEND (Family A)", model_key_present(p8250, KK_SEND), 1);
    CHECK_EQ("8250 has volume", model_key_present(p8250, KK_VOLUP), 1);
    CHECK_EQ("no model maps the wheel yet", model_key_present(p3310, KK_WHEEL_UP), 0);
    CHECK_EQ("out-of-range id", model_key_present(p3310, KK_COUNT), 0);
    CHECK_EQ("3310 LED colour = classic default (0)", (int)p3310->led.lcd_rgb, 0);
    CHECK_EQ("5210 LED colour = orange", (int)p5210->led.lcd_rgb, 0xFFA040);
    CHECK_EQ("8250 LED colour = blue", (int)p8250->led.lcd_rgb, 0x6FA8FF);
    CHECK("ROM-4 5110 has one shared backlight line", model_by_name("5110")->led.single_backlight);
    CHECK("ROM-4 7110 retains separate light channels", !model_by_name("7110")->led.single_backlight);
    CHECK("ROM-4 8810 is a split-light anomaly", !model_by_name("8810")->led.single_backlight);
    CHECK("8810 exposes separate keypad illumination", model_by_name("8810")->led.kbd_rgb != 0);
    CHECK("6210 has split backlight lines", !model_by_name("6210")->led.single_backlight);
    CHECK("6250 has split backlight lines", !model_by_name("6250")->led.single_backlight);
    CHECK_EQ("6210 first light uses I/O 0x20 bit3", model_by_name("6210")->led.lcd_mask, 0x08);
    CHECK_EQ("6210 second light uses I/O 0x33 bit5", model_by_name("6210")->led.kbd_mask, 0x20);
    CHECK("newer 8250 retains split backlight lines", !p8250->led.single_backlight);

    mad2_init(&g_m, model_by_name("6210"));
    mad2_write(&g_tm, 0, 0x20020, 1, 0x08);
    CHECK("6210 I/O 0x20 bit3 lights first channel", g_m.led_lcd);
    CHECK("6210 first channel leaves second off", !g_m.led_kbd);
    mad2_write(&g_tm, 0, 0x20033, 1, 0x20);
    CHECK("6210 I/O 0x33 bit5 independently lights second channel", g_m.led_kbd);

    mad2_init(&g_m, p8250);
    mad2_write(&g_tm, 0, 0x20020, 1, 0x08);
    CHECK("8250 LCD line lights LCD", g_m.led_lcd);
    CHECK("8250 LCD line leaves keypad off", !g_m.led_kbd);
    mad2_write(&g_tm, 0, 0x20033, 1, 0x02);
    CHECK("8250 keypad line lights keypad independently", g_m.led_kbd);

    const char *const shared[] = {"2100", "3610", "5210"};
    for (unsigned i = 0; i < sizeof shared / sizeof *shared; ++i) {
        mad2_init(&g_m, model_by_name(shared[i]));
        mad2_write(&g_tm, 0, MMIO_BASE + 0x20, 1, 0x08);
        CHECK_EQ("shared lights ignore split LCD line", emu_led_bits(&g_tm), 0);
        mad2_write(&g_tm, 0, MMIO_BASE + 0x33, 1, 0x02);
        CHECK_EQ("KBLIGHTS illuminates glass and keys", emu_led_bits(&g_tm), 3);
        mad2_write(&g_tm, 0, MMIO_BASE + 0x20, 1, 0);
        CHECK_EQ("GenIO cannot extinguish the shared light", emu_led_bits(&g_tm), 3);
        mad2_write(&g_tm, 0, MMIO_BASE + 0x33, 1, 0x20);
        CHECK_EQ("KBLIGHTS timeout extinguishes both banks", emu_led_bits(&g_tm), 0);
    }
}

// --- 5110 factory repair-template migration ---------------------------------
// Record 0x0504 in the previous NSE-1 image belonged to the donor handset. Provisioning may
// erase that exact value once, but must preserve any network record subsequently written by
// the emulated firmware and restored through native/browser NVRAM persistence.
static void test_5110_donor_network_record(void) {
    printf("[eeprom] 5110 donor cached-network record migration\n");
    unsetenv("EE5110");
    unsetenv("EE5110_RAW");
    const ModelProfile* p5110 = model_by_name("5110");
    static const uint8_t erased[8] = {
        0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    };
    CHECK("compiled factory blob has no donor network record",
          memcmp(&p5110->i2c_eeprom_default[0x0234], erased, sizeof erased) == 0);

    mad2_init(&g_m, p5110);
    static const uint8_t donor[8] = {
        0x1E, 0x00, 0x21, 0x63, 0x00, 0x00, 0x9C, 0x96,
    };
    memcpy(&g_m.i2c_eeprom[0x0234], donor, sizeof donor);
    eeprom_provision(&g_m, 0);
    CHECK("legacy donor record is erased by runtime migration",
          memcmp(&g_m.i2c_eeprom[0x0234], erased, sizeof erased) == 0);

    static const uint8_t persisted[8] = {
        0x1E, 0x00, 0x02, 0xF8, 0x10, 0x00, 0x01, 0x42,
    };
    memcpy(&g_m.i2c_eeprom[0x0234], persisted, sizeof persisted);
    eeprom_provision(&g_m, 0);
    CHECK("firmware-owned persisted network record is preserved",
          memcmp(&g_m.i2c_eeprom[0x0234], persisted, sizeof persisted) == 0);
}

#include "test_mad2_accessory.h"

static void test_nested_interrupt_guard(void) {
    printf("[irq] nested CTSI guards preserve pending lines and outer mask\n");
    fixture();
    g_m.fiq_mask = g_m.irq_mask = 0;
    mad2_raise_fiq(&g_m, 4);
    mad2_raise_irq(&g_m, 4);
    const uint32_t ctrl = MMIO_BASE + IO_INT_CTRL;
    for (unsigned initial = 5; initial <= 10; initial += 5) {
        mad2_write(&g_tm, 0, ctrl, 1, initial);
        uint32_t outer = mad2_read(&g_tm, 0, ctrl, 1, 0) & 15u;
        mad2_write(&g_tm, 0, ctrl, 1, 10);
        uint32_t inner = mad2_read(&g_tm, 0, ctrl, 1, 0) & 15u;
        mad2_write(&g_tm, 0, ctrl, 1, 10);
        mad2_write(&g_tm, 0, ctrl, 1, inner);
        CHECK_EQ("inner restore keeps FIQ blocked", mad2_fiq_poll(&g_m), -1);
        CHECK_EQ("inner restore keeps IRQ blocked", mad2_irq_poll(&g_m), -1);
        mad2_write(&g_tm, 0, ctrl, 1, outer);
        CHECK_EQ("outer restore preserves FIQ state", mad2_fiq_poll(&g_m), initial == 5 ? 4 : -1);
        CHECK_EQ("outer restore preserves IRQ state", mad2_irq_poll(&g_m), initial == 5 ? 4 : -1);
        CHECK_EQ("guard never consumes FIQ", g_m.fiq_pending, 16);
        CHECK_EQ("guard never consumes IRQ", g_m.irq_pending, 16);
    }
}

#include "test_mad2_timer0.h"

static void test_activity_clock(void) {
    printf("[fiq] masked activity still latches and keeps phase\n");
    fixture();
    const uint32_t period = DCT3_ARM_HZ / 100u;
    g_m.fiq_mask = 0xffu;
    g_m.int_ctrl = 0;
    CHECK_EQ("activity reset", g_m.fiq8_ctrl, 4);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_PUP_FIQ8, 1, 7u);
    CHECK_EQ("write does not assert ACT", g_m.fiq8_ctrl, 5);
    mad2_timers_tick(&g_m, NULL, period - 1u);
    CHECK_EQ("ACT clear before first edge", g_m.fiq8_ctrl, 5);
    mad2_timers_tick(&g_m, NULL, period);
    CHECK_EQ("masked ACT visible at 0x16",
             mad2_read(&g_tm, 0, MMIO_BASE + IO_PUP_FIQ8, 1, 0), 7);
    CHECK("masked activity cannot interrupt", mad2_fiq_poll(&g_m) < 0);
    mad2_timers_tick(&g_m, NULL, period + 97u);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_PUP_FIQ8, 1, 1u);
    CHECK_EQ("unmask retains ACT without W1C", mad2_fiq_poll(&g_m), 8);
    mad2_write(&g_tm, 0, MMIO_BASE + IO_PUP_FIQ8, 1, 3u);
    CHECK_EQ("W1C clears ACT", g_m.fiq8_ctrl, 1);
    mad2_timers_tick(&g_m, NULL, 2u * period);
    CHECK_EQ("unmask and ack keep cadence", mad2_fiq_poll(&g_m), 8);
    mad2_timers_tick(&g_m, NULL, 12u * period);
    CHECK_EQ("late service counts every edge", g_m.fiq8_ticks, 12u);
    for (int control = 6; control >= 2; control -= 4) {
        mad2_write(&g_tm, 0, MMIO_BASE + IO_PUP_FIQ8, 1, control);
        mad2_timers_tick(&g_m, NULL, (20u - control) * period);
        CHECK_EQ("disabled clock remains idle", g_m.fiq8_ctrl, control & 4u);
        CHECK_EQ("disabled clock does not count", g_m.fiq8_ticks, 12u);
    }
}

static void test_sleep_rollover(void) {
    fixture();
    const uint32_t step = 12288u;
    const uint32_t rollover = 32768u * step;
    const uint32_t reg = MMIO_BASE + IO_SLEEP_CTR;
    g_m.fiq_mask = 0xffu;
    mad2_timers_tick(&g_m, NULL, rollover - 1u);
    CHECK_EQ("last sleep count", mad2_read(&g_tm, 0, reg, 2, 0), 0x7fffu);
    CHECK_EQ("sleep high byte", mad2_read(&g_tm, 0, reg, 1, 0), 0x7fu);
    CHECK_EQ("sleep low byte", mad2_read(&g_tm, 0, reg + 1u, 1, 0), 0xffu);
    CHECK_EQ("companion at top", mad2_read(&g_tm, 0, reg + 2u, 2, 0), 0x7fffu);
    CHECK_EQ("T0 cannot post FIQ5", g_m.fiq_pending & 32u, 0);
    mad2_timers_tick(&g_m, NULL, rollover);
    CHECK_EQ("natural sleep wrap", mad2_read(&g_tm, 0, reg, 2, 0), 0);
    CHECK_EQ("fixed companion at zero", mad2_read(&g_tm, 0, reg + 2u, 2, 0), 0x7fffu);
    CHECK_EQ("sleep flag clear at zero", g_m.fiq_pending & 32u, 0);
    mad2_timers_tick(&g_m, NULL, rollover + step);
    CHECK_EQ("sleep flag visible by one", g_m.fiq_pending & 32u, 32u);
    uint8_t retained = g_m.fiq_pending & ~32u;
    mad2_write(&g_tm, 0, MMIO_BASE + IO_FIQ_ACT, 1, 32u);
    mad2_timers_tick(&g_m, NULL, rollover + step * 2u);
    CHECK_EQ("sleep W1C leaves other sources", g_m.fiq_pending, retained);
}

// --- 24C16 bit-bang engine round-trip (refactor Phase 10.9) ------------------
// Drives the hw/eeprom FSM exactly like the firmware bit-bang does (0x24
// direction + 0x20 SCL/SDA edges): START, devaddr, wordaddr, data, STOP.
// Pins the 10.9 split — the engine now lives in src/hw/eeprom/eeprom.c while
// the loader/BusOps stay in src/hw/eeprom/ext_eeprom.c.
static void i2c_clock_byte(uint8_t byte) {
    for (int i = 7; i >= 0; i--) {
        uint8_t sda = (uint8_t)((byte >> i) & 1);
        ext_eeprom_write(&g_m, 0x20, sda);          // SCL low, SDA held
        ext_eeprom_write(&g_m, 0x20, (uint8_t)(sda | 0x04));  // SCL rising clocks it
    }
}

// The 9th (ACK) clock: without it the FSM holds dout and swallows the next
// byte's first edge. Sample ext_eeprom_sda() BEFORE this call (ACK level is
// only driven while the 9th clock is high).
static void i2c_ack_clock(void) {
    ext_eeprom_write(&g_m, 0x20, 0x01);             // SCL low, SDA released
    ext_eeprom_write(&g_m, 0x20, 0x05);             // 9th rising
    ext_eeprom_write(&g_m, 0x20, 0x01);             // falling: leave ACK phase
}

static void test_ext_eeprom_fsm(void) {
    printf("[eeprom] 24C16 bit-bang write round-trip\n");
    unsetenv("EE5110");
    const ModelProfile* p5110 = model_by_name("5110");
    mad2_init(&g_m, p5110);
    uint32_t writes_before = g_m.i2c_eeprom_writes;
    ext_eeprom_write(&g_m, 0x24, 1);                // MCU drives SDA
    ext_eeprom_write(&g_m, 0x20, 0x05);             // idle: SDA=1, SCL=1
    ext_eeprom_write(&g_m, 0x20, 0x04);             // SDA falling while SCL high
    CHECK("START arms the transaction", g_m.i2c_active == 1);
    i2c_clock_byte(0xA0);                           // devaddr: page 0, WRITE
    i2c_ack_clock();
    CHECK("devaddr latches write mode", g_m.i2c_phase == 1 && g_m.i2c_reading == 0);
    i2c_clock_byte(0x35);                           // word address (ends in 1)
    CHECK("wordaddr sets the pointer", g_m.i2c_phase == 2 && g_m.i2c_addr == 0x35);
    CHECK("slave ACKs with SDA high", ext_eeprom_sda(&g_m) == 0);
    i2c_ack_clock();
    i2c_clock_byte(0xAB);                           // data byte
    i2c_ack_clock();
    CHECK("data byte lands in the buffer", g_m.i2c_eeprom[0x35] == 0xAB);
    CHECK("write counted for NVRAM auto-save", g_m.i2c_eeprom_writes == writes_before + 1);
    ext_eeprom_write(&g_m, 0x20, 0x04);             // SDA low while SCL high
    ext_eeprom_write(&g_m, 0x20, 0x05);             // SDA rising: STOP
    CHECK("STOP ends the transaction", g_m.i2c_active == 0);
}

#include "test_mad2_factory.h"

#ifndef __EMSCRIPTEN__
extern int mad2_dsp_c54x_test_data_write_relevant(uint16_t addr);

static void test_5110_data_write_filter(void)
{
    pid_t pid;
    int status;

    /* The mask is process-startup cached.  Use fresh children so the default
     * and explicitly enabled diagnostic configurations are independent. */
    pid = fork();
    if (pid == 0) {
        clearenv();
        _exit(mad2_dsp_c54x_test_data_write_relevant(0x3000u) ||
              mad2_dsp_c54x_test_data_write_relevant(0x00ACu) ||
              !mad2_dsp_c54x_test_data_write_relevant(0x0284u));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("default DARAM callback mask keeps RF mirror diagnostic-off", 0);
    else
        CHECK("default DARAM callback mask keeps RF mirror diagnostic-off", 1);

    pid = fork();
    if (pid == 0) {
        clearenv();
        setenv("DSP54_RF_WINDOWTRACE", "1", 1);
        _exit(!mad2_dsp_c54x_test_data_write_relevant(0x00ACu));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("RF window diagnostic admits mirror addresses", 0);
    else
        CHECK("RF window diagnostic admits mirror addresses", 1);

    pid = fork();
    if (pid == 0) {
        clearenv();
        setenv("DSP54_RSSI_SWEEP_TRACE", "1", 1);
        _exit(!mad2_dsp_c54x_test_data_write_relevant(0x00ACu) ||
              !mad2_dsp_c54x_test_data_write_relevant(0x00ABu));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("RSSI sweep diagnostic admits mode and energy cells", 0);
    else
        CHECK("RSSI sweep diagnostic admits mode and energy cells", 1);

    pid = fork();
    if (pid == 0) {
        clearenv();
        setenv("DSP54_RSSI_SWEEP_TRACE", "0", 1);
        _exit(mad2_dsp_c54x_test_data_write_relevant(0x00ACu) ||
              mad2_dsp_c54x_test_data_write_relevant(0x00ABu));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("disabled RSSI sweep diagnostic admits no cells", 0);
    else
        CHECK("disabled RSSI sweep diagnostic admits no cells", 1);

    pid = fork();
    if (pid == 0) {
        clearenv();
        _exit(mad2_dsp_c54x_test_data_write_relevant(0x08E4u));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("first-op80 producer observer is off by default", 0);
    else
        CHECK("first-op80 producer observer is off by default", 1);

    pid = fork();
    if (pid == 0) {
        clearenv();
        setenv("DSP54_FIRST_OP80_PRODUCER", "1", 1);
        _exit(mad2_dsp_c54x_test_data_write_relevant(0x08E4u));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("first-op80 producer observer requires private observation", 0);
    else
        CHECK("first-op80 producer observer requires private observation", 1);

    pid = fork();
    if (pid == 0) {
        clearenv();
        setenv("DSP54_FIRST_OP80_PRODUCER", "1", 1);
        setenv("DSP54_PRIVATE_OBS", "1", 1);
        _exit(!mad2_dsp_c54x_test_data_write_relevant(0x08E4u));
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        CHECK("first-op80 producer observer admits the tail cell", 0);
    else
        CHECK("first-op80 producer observer admits the tail cell", 1);
}

static int capture_first_op80_case(int private_obs, int observer_on,
                                   char *output, size_t output_size)
{
    int pipefd[2];
    pid_t pid;
    int status;
    int captured = 0;

    if (pipe(pipefd) != 0)
        return 0;
    pid = fork();
    if (pid == 0) {
        Dsp54 *dsp;
        uint16_t saved[4];
        Dsp54Status before = {0}, after = {0};
        int ok = 1;
        close(pipefd[0]);
        dup2(pipefd[1], STDERR_FILENO);
        close(pipefd[1]);
        clearenv();
        if (private_obs)
            setenv("DSP54_PRIVATE_OBS", "1", 1);
        setenv("DSP54_PRIVATE_OBS_AUDIT", "1", 1);
        if (observer_on)
            setenv("DSP54_FIRST_OP80_PRODUCER", "1", 1);
        dsp54_diag_edge_config_reset();
        dsp = dsp54_fixture_blank(DSP54_IMAGE_ROM6_PROGRAM);
        if (!dsp)
            _exit(2);
        /* Cursor E2 -> 82 is a wrapped four-slot span: a one-byte record
         * at E2/E3 followed by the first op80 record at slot 80/81. */
        dsp54_fixture_hpi_write(dsp, 0x08E2u, 0x0101u);
        dsp54_fixture_hpi_write(dsp, 0x08E3u, 0x0000u);
        dsp54_fixture_hpi_write(dsp, 0x0880u, 0x0180u);
        dsp54_warm_reset(dsp, 0x0880u);
        saved[0] = dsp54_data_peek(dsp, 0x0880u);
        saved[1] = dsp54_data_peek(dsp, 0x0881u);
        saved[2] = dsp54_data_peek(dsp, 0x2639u);
        saved[3] = dsp54_data_peek(dsp, 0x265Au);
        dsp54_status(dsp, &before);
        dsp54_diag_edge_first_op80_producer_write(dsp, 0x00E2u, 0x0082u);
        dsp54_diag_edge_first_op80_producer_write(dsp, 0x0082u, 0x0083u);
        dsp54_status(dsp, &after);
        ok &= saved[0] == dsp54_data_peek(dsp, 0x0880u);
        ok &= saved[1] == dsp54_data_peek(dsp, 0x0881u);
        ok &= saved[2] == dsp54_data_peek(dsp, 0x2639u);
        ok &= saved[3] == dsp54_data_peek(dsp, 0x265Au);
        ok &= memcmp(&before, &after, sizeof before) == 0;
        if (!observer_on || !private_obs)
            ok &= dsp54_diag_private_observation_count() == 0u;
        else
            ok &= dsp54_diag_private_observation_count() != 0u;
        dsp54_destroy(dsp);
        _exit(ok ? 0 : 1);
    }
    close(pipefd[1]);
    FILE *stream = fdopen(pipefd[0], "r");
    if (stream) {
        if (output_size) {
            const size_t length = fread(output, 1, output_size - 1u, stream);
            output[length] = '\0';
        }
        /* Consume the rest so a long report can finish before the child exits. */
        while (fgetc(stream) != EOF)
            ;
        captured = !ferror(stream);
        fclose(stream);
    } else {
        close(pipefd[0]);
    }
    if (pid < 0 || waitpid(pid, &status, 0) != pid ||
        !WIFEXITED(status) || WEXITSTATUS(status) != 0)
        return 0;
    return captured;
}

static void test_first_op80_producer_observer(void)
{
    char output[2048];

    CHECK("first-op80 observer off has no private reads",
          capture_first_op80_case(0, 0, output, sizeof output) &&
          strstr(output, "FIRST-OP80-PRODUCER") == NULL);
    CHECK("first-op80 observer private-off has no private reads",
          capture_first_op80_case(0, 1, output, sizeof output) &&
          strstr(output, "FIRST-OP80-PRODUCER") == NULL);
    CHECK("first-op80 observer matches wrapped span once",
          capture_first_op80_case(1, 1, output, sizeof output) &&
          strstr(output, "FIRST-OP80-PRODUCER span=00e2->0082 words=4") != NULL &&
          strstr(output, "op_off=2 op_idx=0080 op=80") != NULL &&
          strstr(output, "writer_op=0180") != NULL &&
          strstr(output, "d2639=") != NULL &&
          strstr(output, "d265a=") != NULL &&
          strstr(output, "d0543=") != NULL);
    CHECK("first-op80 observer is one-shot",
          capture_first_op80_case(1, 1, output, sizeof output) &&
          strstr(output, "FIRST-OP80-PRODUCER") != NULL &&
          strstr(strstr(output, "FIRST-OP80-PRODUCER") + 1,
                 "FIRST-OP80-PRODUCER") == NULL);
}

/* Legacy mailbox cursor follows backend ownership (F-A): HLE engines keep
 * their own; the c54x path reads its bridge context (NULL before backend
 * init — same zeros the shared field had). */
static uint16_t legacy_cursor(const Dct3Machine *mach) {
    const DspOps *d = machine_active_dsp(mach);
    if (d == &mad2_dsp_rom6) return mach->mad2.rom6.drv.mdisnd_prev;
    if (d == &mad2_dsp_rom4) return mach->mad2.rom4.drv.mdisnd_prev;
    {
        const Dsp54BridgeCtx *bc = (const Dsp54BridgeCtx *)mach->mad2.dsp_backend;
        return bc ? bc->drv.mdisnd_prev : 0u;
    }
}

/* MDISND is an observation/diagnostic stream.  Advancing the real HPI tail
 * must not configure the RF model; RF state comes from hardware port traffic. */
static void test_5110_mdisnd_is_diagnostic_only(void)
{
    static const uint8_t payload[20] = {
        0x04, 0x05, 0x05, 0x41, 0x02, 0x71, 0x01, 0x80,
        0x80, 0x00, 0x00, 0x01, 0x00, 0x2B, 0x00, 0x00,
        0x2B, 0x00, 0x00, 0x00,
    };
    char old_cosim[32];
    const char *previous = getenv("DSP54_COSIM");
    int had_previous = previous != NULL;
    CobbaRfNativeChannelState state;
    CobbaRfNativeChannelState before;
    const ModelProfile *profile = model_by_name("5110");

    if (had_previous) {
        strncpy(old_cosim, previous, sizeof old_cosim - 1u);
        old_cosim[sizeof old_cosim - 1u] = '\0';
    }
    setenv("DSP54_COSIM", "1", 1);
    machine_init(&g_mach, profile);
    if (!g_mem)
        g_mem = calloc(1, TEST_RAM_SIZE);
    memset(g_mem, 0, TEST_RAM_SIZE);
    g_mach.mad2.mem = g_mem;
    g_mach.mad2.mem_mask = TEST_RAM_SIZE - 1u;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_mach.cobba_rf));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    cobba_rf_native_channel_state(&g_mach.cobba_rf.radio, &state);
    before = state;
    CHECK("native channel starts invalid before MDISND", state.valid == 0u);

    /* The MDISND ring is BE halfword-framed: {length,opcode}, then ten
     * payload words.  The producer cursor is a word index, so 0x000B is the
     * first tail after this one 20-byte record. */
    mad2_write(&g_mach, 0, g_mach.mad2.fw.mdisnd_q, 2, 0x1402u);
    for (unsigned i = 0; i < sizeof payload / 2u; ++i) {
        uint16_t word = (uint16_t)(((uint16_t)payload[2u * i] << 8) |
                                   payload[2u * i + 1u]);
        mad2_write(&g_mach, 0, g_mach.mad2.fw.mdisnd_q + 2u * (i + 1u), 2, word);
    }
    /* Neither the staged record nor its commit edge has RF authority. */
    cobba_rf_native_channel_state(&g_mach.cobba_rf.radio, &state);
    CHECK("MDISND payload leaves native channel invalid", state.valid == 0u);
    CHECK("MDISND payload leaves native-channel snapshot unchanged",
          memcmp(&before, &state, sizeof state) == 0);
    CHECK_EQ("legacy HLE cursor starts untouched", legacy_cursor(&g_mach), 0u);
    mad2_write(&g_mach, 0, g_mach.mad2.fw.mdisnd_tail, 2, 0x000Bu);
    cobba_rf_native_channel_state(&g_mach.cobba_rf.radio, &state);
    CHECK("MDISND tail commit leaves native channel invalid", state.valid == 0u);
    CHECK("MDISND tail commit leaves native-channel snapshot unchanged",
          memcmp(&before, &state, sizeof state) == 0);
    CHECK_EQ("native HPI commit does not enter legacy mailbox HLE",
             legacy_cursor(&g_mach), 0u);

    /* Continue through the callback which c54x_lazy_init() registered on the
     * real core.  A single publication is enough to prove the production
     * address-level path; the independent bridge test covers the four-lane
     * SABM decode. */
    {
        static const uint16_t pass1[8] = {
            0x028Bu, 0x028Au, 0x0289u, 0x0288u,
            0x0287u, 0x0286u, 0x0285u, 0x0284u,
        };
        static const uint16_t pass2[8] = {
            0x028Bu, 0x028Au, 0x0289u, 0x0288u,
            0x0287u, 0x0286u, 0x0285u, 0x0284u,
        };
        static const uint16_t repack[4] = {
            0x028Bu, 0x028Au, 0x0289u, 0x0288u,
        };
        uint16_t current[8] = { 0 };
        CobbaRfTxBridgeStats stats;

        Dsp54BridgeCtx *bridge = g_mach.mad2.dsp_backend;
        Dsp54 *dsp = bridge ? bridge->dsp : NULL;
        const size_t size = dsp54_device_state_size();
        void *snapshot = malloc(size);
        CHECK("production TX callback survives device snapshot/load",
              snapshot && dsp54_device_save(dsp, snapshot, size) == 0 &&
              dsp54_device_restore(dsp, snapshot, size) == 0);
        free(snapshot);

        GsmBtsRach rach_before, rach_after;
        CobbaRfTxBridgeStats callback_before, callback_after;
        cobba_rf_tx_bridge_stats(&g_mach.cobba_rf.radio, &callback_before);
        CHECK("irrelevant DARAM store bypasses TX callback fan-out",
              dsp54_fixture_guest_store(dsp, 0x3000u, 0x1234u) == 1);
        cobba_rf_tx_bridge_stats(&g_mach.cobba_rf.radio, &callback_after);
        CHECK_EQ("irrelevant DARAM store leaves TX callback count unchanged",
                 callback_after.data_write_callbacks,
                 callback_before.data_write_callbacks);
        CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_mach.cobba_rf));
        cobba_rf_rach_ledger(&cobba_owner2, &rach_before);
        /* These words lie outside the empirically correlated host-visible
         * HPI range.  Even a complete-looking private tuple must not create
         * an RF request without a recovered external transaction. */
        CHECK("registered callback clears old RACH command",
              dsp54_fixture_guest_store(dsp, 0x1838u, 0x0000u) == 1);
        CHECK("old RA store is observation only",
              dsp54_fixture_guest_store(dsp, 0x1967u, 0x0017u) == 1);
        CHECK("old delta store is observation only",
              dsp54_fixture_guest_store(dsp, 0x195eu, 0x0000u) == 1);
        CHECK("old base store is observation only",
              dsp54_fixture_guest_store(dsp, 0x195fu, 0x1df3u) == 1);
        CHECK("registered callback accepts private RACH command edge",
              dsp54_fixture_guest_store(dsp, 0x1838u, 0x0400u) == 1);
        CHECK("registered callback accepts private RA",
              dsp54_fixture_guest_store(dsp, 0x1967u, 0x0017u) == 1);
        CHECK("registered callback accepts private delta",
              dsp54_fixture_guest_store(dsp, 0x195eu, 0x0006u) == 1);
        CHECK("registered callback accepts private base",
              dsp54_fixture_guest_store(dsp, 0x195fu, 0x2253u) == 1);
        CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_mach.cobba_rf));
        cobba_rf_rach_ledger(&cobba_owner3, &rach_after);
        CHECK_EQ("private RACH stores do not request RF",
                 rach_after.request_count, rach_before.request_count);
        CHECK_EQ("private RACH stores do not queue RF",
                 rach_after.pending, rach_before.pending);

        /* The registered data-write callback observes the dispatch-fresh
         * services cache: run the backend sync exactly as the scheduler
         * does before driving core stores, so the TX-lane arm sees RF. */
        {
            DspHostServices svc = machine_dsp_services(&g_mach);
            void *ctx = machine_dsp_ctx(&g_mach.mad2, &mad2_dsp_c54x);
            if (ctx)
                mad2_dsp_c54x.sync_cycle(ctx, &svc, g_mach.mad2.rtc_mono);
        }
        cobba_rf_tx_lanes_begin_block(&g_mach.cobba_rf.bts, &g_mach.cobba_rf.radio, &g_mach.cobba_rf.observer);
        for (unsigned i = 0; i < 8u; ++i) {
            uint16_t addr = pass1[i];
            uint16_t value = (uint16_t)(0x1000u + i);
            CHECK("registered core callback accepts pass-1 store",
                  dsp54_fixture_guest_store(dsp, addr, value) == 1);
            current[addr - 0x0284u] = value;
        }
        for (unsigned i = 0; i < 8u; ++i) {
            uint16_t addr = pass2[i];
            uint16_t value = (uint16_t)(0x2000u + i);
            CHECK("registered core callback accepts pass-2 store",
                  dsp54_fixture_guest_store(dsp, addr, value) == 1);
            current[addr - 0x0284u] = value;
        }
        for (unsigned i = 0; i < 4u; ++i) {
            uint16_t addr = repack[i];
            uint16_t value = (uint16_t)(0x3000u + i);
            CHECK("registered core callback accepts repack store",
                  dsp54_fixture_guest_store(dsp, addr, value) == 1);
            current[addr - 0x0284u] = value;
        }
        CHECK("registered core callback accepts repack tail store",
              dsp54_fixture_guest_store(dsp, 0x0287u, 0x3004u) == 1);
        current[3] = 0x3004u;
        CHECK("registered core callback accepts TX ready lane",
              dsp54_fixture_guest_store(dsp, 0x0287u,
                                            (uint16_t)(current[3] | 0x0600u)) == 1);
        cobba_rf_tx_bridge_stats(&g_mach.cobba_rf.radio, &stats);
        CHECK_EQ("permitted TX lane stores publish once",
                 stats.lane_published, 1u);
    }
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(&(g_mach.cobba_rf));
    cobba_rf_tx_bridge_reset(&cobba_owner4);

    if (had_previous)
        setenv("DSP54_COSIM", old_cosim, 1);
    else
        unsetenv("DSP54_COSIM");
}
#endif

/* BTS PLMN parses independently of SIM identity (refactor Phase 7.7):
 * "MCC-MNC" decimal into 3-byte LAI packing (MNC filler 0xF iff 2-digit). */
static void test_bts_plmn_parse(void) {
    uint8_t out[3] = { 0xAAu, 0xAAu, 0xAAu };
    CHECK("plmn parse 001-01", mad2_plmn_parse("001-01", out) == 1);
    CHECK_EQ("plmn 001-01 b0", out[0], 0x00u);
    CHECK_EQ("plmn 001-01 b1", out[1], 0xF1u);
    CHECK_EQ("plmn 001-01 b2", out[2], 0x10u);
    CHECK("plmn parse 310-260", mad2_plmn_parse("310-260", out) == 1);
    CHECK_EQ("plmn 310-260 b0", out[0], 0x13u);
    CHECK_EQ("plmn 310-260 b1", out[1], 0x00u);
    CHECK_EQ("plmn 310-260 b2", out[2], 0x62u);
    CHECK("plmn reject empty", mad2_plmn_parse("", out) == 0);
    CHECK("plmn reject no-dash", mad2_plmn_parse("00101", out) == 0);
    CHECK("plmn reject 1-digit MNC", mad2_plmn_parse("001-1", out) == 0);
    CHECK("plmn reject 4-digit MNC", mad2_plmn_parse("001-0123", out) == 0);
    CHECK("plmn reject trailing", mad2_plmn_parse("001-01x", out) == 0);
    CHECK("plmn reject null", mad2_plmn_parse(0, out) == 0);
}

static void test_sim_auth(void) {
    printf("[sim] A3/A8 authentication\n");
    uint8_t key[16], challenge[16], vector[12];
    memset(key, 0xFF, sizeof key);
    key[15] = 7;
    for (int i = 0; i < 16; ++i) challenge[i] = (uint8_t)i;
    static const uint8_t expected[12] = {
        0xE6,0xF6,0x04,0xC9,0x2A,0x93,0x6F,0x75,0x50,0x91,0x28,0x00
    };
    sim_auth_vector(key, challenge, vector);
    CHECK("A3/A8 SRES and Kc regression vector", !memcmp(vector, expected, 12));
    challenge[15] ^= 1;
    sim_auth_vector(key, challenge, vector);
    CHECK("challenge affects SRES", memcmp(vector, expected, 4));
    CHECK("challenge affects Kc", memcmp(vector + 4, expected + 4, 8));
}

// --- Audio: unified buzzer -> PCM mixer (emu_audio.c) -----------------------
// Capture sink: count total + non-zero (tone) samples and the first tone index.
static long  g_au_total, g_au_tone, g_au_first = -1;
static void au_sink(struct Mad2* m, int ch, int16_t s) {
    (void)m;
    if (ch != 1) return;
    if (s != 0 && g_au_first < 0) g_au_first = g_au_total;
    if (s != 0) g_au_tone++;
    g_au_total++;
}
static unsigned separate_codec_count, separate_side_count, separate_side_nonzero;
static int separate_codec_changed;
static unsigned separate_control_count;
static uint16_t separate_control_divider;
static uint8_t separate_control_on;
static void separate_buzzer_control(uint64_t cycle, uint16_t divider, uint8_t enabled)
{
    (void)cycle;
    ++separate_control_count;
    separate_control_divider = divider;
    separate_control_on = enabled;
}
static void separate_buzzer_sink(Mad2 *m, int channel, int16_t sample)
{
    (void)m;
    if (channel == 1) {
        ++separate_codec_count;
        separate_codec_changed |= sample != 1234;
    } else if (channel == 2) {
        ++separate_side_count;
        separate_side_nonzero += sample != 0;
    }
}
static void test_independent_buzzer(void)
{
    machine_fixture();
    Mad2 *m = &g_mach.mad2;
    emu_set_audio_sink(m, separate_buzzer_sink);
    emu_set_buzzer_sink(m, separate_buzzer_control);
    separate_codec_count = separate_side_count = separate_side_nonzero = 0;
    separate_control_count = 0;
    separate_codec_changed = 0;
    mad2_write(&g_mach, 0, MMIO_BASE + 0x1C, 2, 9856);
    mad2_write(&g_mach, 0, MMIO_BASE + 0x15, 1, 0x20);
    for (unsigned i = 1; i <= 1000; ++i) {
        m->rtc_mono = i * 1625u;
        emu_audio_mix_codec_frame(m, m->rtc_mono, 8000, 1234);
        emu_audio_render(m, machine_active_dsp(&g_mach));
    }
    CHECK_EQ("separate buzzer preserves every codec sample", separate_codec_count, 1000);
    CHECK_EQ("separate buzzer never adds to codec words", separate_codec_changed, 0);
    CHECK_EQ("separate buzzer does not use the RF PCM sideband", separate_side_count, 0);
    CHECK("separate buzzer publishes control writes", separate_control_count >= 2);
    CHECK_EQ("separate buzzer control retains divider", separate_control_divider, 9856);
    CHECK_EQ("separate buzzer control retains enable", separate_control_on, 1);
    CHECK_EQ("separate buzzer preserves the codec rate", (unsigned)m->pcm_rate, 8000);
    CHECK_EQ("separate buzzer does not rewrite divider", m->buzz_div, 9856);
    emu_set_buzzer_sink(m, NULL);
}
static void test_audio_mixer(void) {
    printf("[audio] unified buzzer -> PCM mixer (sample-accurate onset)\n");
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;

    // A ~30 ms chirp at divider 13000 (freq = 13 MHz / 13000 = 1 kHz). Timeline in rtc_mono
    // cycles (13 MHz): boot to 100k, divider set, buzzer ON, +390k cyc (30 ms) ON, then OFF.
    // The mixer streams CONSTANTLY (idle = silence samples), so the pre-ON span is zeros.
    const uint64_t ARM = 13000000ull, CODEC = EMU_AUDIO_HZ;   // mixer renders at 48 kHz
    g_m.rtc_mono = 100000;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);   // divider (word write) -> 1 kHz
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);    // PUP bit5 = buzzer ON (stamps onset here)
    CHECK_EQ("no tone emitted before the ON edge", g_au_tone, 0);
    long onset_expect = g_au_total;                    // stream position at the ON write

    uint64_t on_cyc = 390000;                          // ~30 ms
    g_m.rtc_mono += on_cyc;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);    // OFF -> flushes the exact ON span as PCM
    long want = (long)((on_cyc * CODEC) / ARM);        // 1440 samples @48k
    long span = g_au_total - onset_expect;             // stream positions are exact (constant stream)
    CHECK("ON span matches duration on the stream grid (+/-1)",
          span >= want - 1 && span <= want + 1);
    // The low-passed square crosses zero, so count nonzero loosely: most of the span voiced.
    CHECK("waveform present for most of the ON span", g_au_tone > want / 2);
    CHECK("onset lands exactly at the ON-write stream position", g_au_first == onset_expect);

    // The stream keeps flowing after the OFF edge (constant stream, no stop): a short
    // release ramp (<= ~64 samples, the anti-click envelope ring-down) then pure silence.
    g_m.rtc_mono += 400000;
    long tone_before = g_au_tone, total_before = g_au_total;
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    CHECK("post-OFF: only the release ramp is non-silent (<= 70 samples)",
          g_au_tone - tone_before >= 1 && g_au_tone - tone_before <= 70);
    CHECK("stream continues (silence) after the tone", g_au_total > total_before);

    // REGRESSION (buzzer permanently muted once the DSP codec speaks): the first
    // ch1 codec sample of a cosim session — DSP boot self-test loopback, long
    // before any keypress — latches pcm_codec_seen. The HLE *tone* still stands
    // down under codec ownership (cosim plays tones via the codec DXR; doubling
    // must be avoided), but the *buzzer* keeps mixing — at codec frame cadence,
    // saturating-added into each captured ch1 frame (see pcm_capture_codec_frame).
    // A mixer-grid 48 kHz render post-latch would play ~6x slow and flood the
    // ring, so the buzzer rides the 8 kHz codec frames instead.
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;
    // Pre-codec baseline: a 30 ms chirp emits voiced ch1 samples.
    g_m.rtc_mono = 100000;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);   // divider -> 1 kHz
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);     // ON
    g_m.rtc_mono += 390000;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);     // OFF
    CHECK("pre-codec buzz emits voiced ch1 samples", g_au_tone > 0);
    // First codec frame of the session via the production path (c54x DXR tap):
    // latches codec ownership. Silent frame, so any later nonzero is the buzz.
    long latched_base = g_au_total;
    pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    CHECK_EQ("codec frame reaches the ch1 sink", g_au_total, latched_base + 1);
    // Buzz again with the codec streaming: 240 silent 8 kHz frames across a
    // 30 ms ON span (13 MHz / 8000 Hz = 1625 cycles/frame).
    g_au_tone = 0;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);     // ON
    for (int i = 0; i < 240; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);     // OFF
    CHECK("post-codec buzz still mixes into codec frames", g_au_tone > 120);
    // Buzz OFF + codec still streaming: frames return to silence (no stuck
    // voice). Drain the short release ring-down first, then assert pure silence.
    for (int i = 0; i < 32; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    g_au_tone = 0; long silent_base = g_au_total;
    for (int i = 0; i < 80; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    CHECK_EQ("buzz-off codec frames are silent again", g_au_tone, 0);
    CHECK_EQ("codec stream keeps flowing while buzz is off", g_au_total - silent_base, 80);

    // STALE CARRIER (live failure: ring/composer on idle DSP — standby delivers no
    // codec frames, so the buzz had no carrier and stayed silent despite BZ lit).
    // With the frame clock gated off, the mixer must drive the 8 kHz voice itself.
    g_au_tone = 0; long stale_base = g_au_total;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);     // ON (no frames flow)
    g_m.rtc_mono += 1625u * 240u;                        // 30 ms standby, no capture
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);     // OFF
    // 30 ms at codec cadence = 240 samples (a 48 kHz mixer-grid render would emit
    // 1440 and play ~6x slow — the count pins the cadence, not just presence).
    CHECK_EQ("stale carrier: 8 kHz buzz with no codec frames", g_au_total - stale_base, 240);
    CHECK("stale buzz is voiced", g_au_tone > 120);
    // Release ring-down through flowing frames again, then silence (as before).
    for (int i = 0; i < 32; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    // HLE tone stands down under codec ownership (no double beep): tone regs
    // set + silent codec frames -> still silence.
    g_m.mem[DCT3_TONE_AMP]      = 0x00; g_m.mem[DCT3_TONE_AMP + 1]  = 0x40;
    g_m.mem[DCT3_TONE_OSC1]     = 0x0E; g_m.mem[DCT3_TONE_OSC1 + 1] = 0x10;
    g_au_tone = 0;
    for (int i = 0; i < 80; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    CHECK_EQ("HLE tone stood down while codec owns the sink", g_au_tone, 0);

    // DSP HLE tone producer: writing the COBBA tone registers (amp + osc1 freq in RAM)
    // makes the mixer synthesize a sine into the same PCM stream — the keypad beep the GUI
    // previously had no voice for. 900 Hz = reg 0x0E10 (1/4-Hz units) at amp != 0.
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;
    g_m.mem[DCT3_TONE_AMP]      = 0x00; g_m.mem[DCT3_TONE_AMP + 1]  = 0x40;  // amp != 0 (BE)
    g_m.mem[DCT3_TONE_OSC1]     = 0x0E; g_m.mem[DCT3_TONE_OSC1 + 1] = 0x10;  // 0x0E10 -> 900 Hz
    g_m.rtc_mono = 100000;
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));                            // sync cursor (no output yet)
    long tone_total0 = g_au_total;
    g_m.rtc_mono += 390000;                            // ~30 ms of tone
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    long want_tone = (long)((390000ull * (uint64_t)EMU_AUDIO_HZ) / 13000000ull);
    CHECK("HLE tone emits PCM for the tone duration",
          g_au_total - tone_total0 >= want_tone - 2 && g_au_total - tone_total0 <= want_tone + 2);
    CHECK("HLE tone is a non-trivial waveform (not all zero)", g_au_tone > 0);

    // Amplitude gate: amp == 0 -> the stream is pure silence (samples flow, all zero).
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;
    g_m.mem[DCT3_TONE_OSC1] = 0x0E; g_m.mem[DCT3_TONE_OSC1 + 1] = 0x10;      // freq set, amp = 0
    g_m.rtc_mono = 100000; emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    g_m.rtc_mono += 390000; emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    CHECK_EQ("HLE tone gated off when amplitude == 0 (silence only)", g_au_tone, 0);
    CHECK("constant stream still flows while gated", g_au_total > 0);
}

// --- dbgcon: emulator-only developer console port ----------------------------
static void test_dbgcon(void) {
    printf("[dbgcon] fake MMIO developer console @0x%05X\n", DCT3_DBGCON_CHAR);
    fixture();
    // CHAR port: byte writes assemble a line, '\n' flushes (prints above the checks).
    const char* msg = "OK\n";
    for (const char* p = msg; *p; ++p) mad2_write(&g_tm, 0, DCT3_DBGCON_CHAR, 1, (uint8_t)*p);
    CHECK_EQ("CHAR writes counted", g_m.dbgcon_writes, 3);
    CHECK_EQ("newline flushed the line buffer", g_m.dbgcon_len, 0);
    // 32-bit write appends MSB-first (BE store order): 'A','B','C','\n' in one str.
    mad2_write(&g_tm, 0, DCT3_DBGCON_CHAR, 4, 0x4142430Au);
    CHECK_EQ("word write assembled+flushed MSB-first", g_m.dbgcon_len, 0);
    // HEX port prints immediately; must not disturb the CHAR buffer.
    mad2_write(&g_tm, 0, DCT3_DBGCON_HEX, 4, 0xCAFE);
    CHECK_EQ("HEX write counted", g_m.dbgcon_writes, 5);
    // Presence probe: reads return 0xDEADBEEF truncated per size (BE order).
    CHECK_EQ("probe read (word)", mad2_read(&g_tm, 0, DCT3_DBGCON_CHAR, 4, 0), 0xDEADBEEFu);
    CHECK_EQ("probe read (half)", mad2_read(&g_tm, 0, DCT3_DBGCON_CHAR, 2, 0), 0xDEADu);
    CHECK_EQ("probe read (byte)", mad2_read(&g_tm, 0, DCT3_DBGCON_CHAR, 1, 0), 0xDEu);
}

// --- DSP phase-2 codeblock demand-page sequence -----------------------------
// The running DSP demand-pages its runtime blocks at [0x100E2] in the order
// loader(0x14) -> main(0x01) -> overlay(0x02) (ROM6 bridge ground truth,
// 2026-07-17; resolves faithfulness gap 6-1 vs the old always-0x01 model).
// Drive the pump directly: latch dsp_running, fire a pump tick, then feed the
// firmware's "block done" reply (0x0004) and assert the request word advances.
static void test_dsp_codeblock(void) {
    printf("[dsp] phase-2 codeblock demand-page sequence 0x14->0x01->0x02\n");
    const ModelProfile* p = fixture();
    const uint32_t req   = p->fw.dsp_cb_req;      // 0x100E2 — request halfword (BE; id in low byte)
    const uint32_t reply = p->fw.dsp_cb_reply;    // 0x100E4 — firmware's ack word
    g_m.rom4.drv.running = 1;                           // pretend the DSP code is live (phase 2)

    // Event-driven pump: arm the code-block deadline and advance rtc_mono past it so the
    // tick fires. A fresh reqblk (0) seeds the sequence at the loader block.
    g_m.rom4.drv.cb_deadline_cyc = g_m.rtc_mono + 1; g_m.rtc_mono += 1; dsp_mailbox_tick(&g_m, &g_m.rom4.drv);
    CHECK_EQ("phase-2 seeds request at loader block", g_mem[req + 1], 0x14);

    // Firmware finishes the loader (reply 0x0004) -> the reply handler advances to the main
    // block and re-arms the deadline; advancing rtc_mono past it fires the request.
    dsp_mailbox_write(&g_m, reply, 2, 0x0004, &g_m.rom4.drv);
    g_m.rtc_mono += 256; dsp_mailbox_tick(&g_m, &g_m.rom4.drv);
    CHECK_EQ("loader done -> requests main block", g_mem[req + 1], 0x01);

    // Firmware finishes the main block -> DSP asks for the runtime overlay.
    dsp_mailbox_write(&g_m, reply, 2, 0x0004, &g_m.rom4.drv);
    g_m.rtc_mono += 256; dsp_mailbox_tick(&g_m, &g_m.rom4.drv);
    CHECK_EQ("main done -> requests overlay block", g_mem[req + 1], 0x02);

    // Overlay done -> upload complete: the deadline clears (pump idle, no further block queued).
    dsp_mailbox_write(&g_m, reply, 2, 0x0004, &g_m.rom4.drv);
    CHECK_EQ("overlay done -> upload complete (pump idle)", g_m.rom4.drv.cb_deadline_cyc, 0);

    // A partial-block reply (0x0002, not 0x0004) re-arms the deadline but does NOT advance the block id.
    g_m.rom4.drv.cb_deadline_cyc = 0;
    dsp_mailbox_write(&g_m, reply, 2, 0x0002, &g_m.rom4.drv);
    CHECK("partial reply re-arms the pump", g_m.rom4.drv.cb_deadline_cyc != 0);
    g_m.rtc_mono += 256; dsp_mailbox_tick(&g_m, &g_m.rom4.drv);
    CHECK_EQ("partial reply keeps the same block id", g_mem[req + 1], 0x02);
}

// Owned RF/BTS instance defaults (refactor Phase 6): mad2_init must seed
// the per-machine CobbaRfState exactly like the legacy g_rf initializer.
static void test_cobba_rf_defaults(void) {
    const ModelProfile* prof = machine_fixture();
    (void)prof;
    CHECK_EQ("rf default lastch", g_mach.cobba_rf.lastch, 0xFFFFFFFFu);
    CHECK_EQ("rf default synth_arfcn", g_mach.cobba_rf.handset.synth_arfcn, 0xFFFFu);
    CHECK_EQ("rf default capdump_any", g_mach.cobba_rf.observer.capdump_any, 1);
    CHECK_EQ("rf default capdump_hi", g_mach.cobba_rf.observer.capdump_hi, 0xFFFFFFFFu);
    CHECK_EQ("rf default ccch_fillbyte", g_mach.cobba_rf.observer.ccch_fillbyte, 0xF0u);
    CHECK_EQ("rf default ccch_fillfsbyte", g_mach.cobba_rf.observer.ccch_fillfsbyte, 0xF0u);
    CHECK_EQ("rf default bts_dummy_epoch", g_mach.cobba_rf.radio.dummy_epoch, UINT_MAX);
}

/* Phase 6 exit criterion: two machines run independently without sharing RF
 * state. Drive machine A through advance/sample/clock traffic; machine B
 * (same profile, freshly inited, never stepped) must remain at defaults,
 * and A's image must equal an identically-driven solo machine. */
static void drive_rf_traffic(CobbaRfState *st) {
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(st);
    cobba_rf_advance(&cobba_owner, 1000u);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(st);
    cobba_rf_sync_advance(&cobba_owner2, 500u);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(st);
    cobba_rf_master_cycle(&cobba_owner3, 2000u, NULL);
    CobbaRfOwner cobba_owner4 = cobba_rf_owner_from_state(st);
    (void)cobba_rf_sample(&cobba_owner4, 1u);
    (void)cobba_rf_bts_queue_page(&st->bts, &st->radio, &st->handset, st->bts_on, st->bts_locked, st->bts_phase_qs, "123456789");
    CobbaRfOwner cobba_owner5 = cobba_rf_owner_from_state(st);
    cobba_rf_advance(&cobba_owner5, 4000u);
    CobbaRfOwner cobba_owner6 = cobba_rf_owner_from_state(st);
    cobba_rf_clock_block(&cobba_owner6, 1u, 10u);
}

static void test_two_machines_rf_isolation(void) {
    static Dct3Machine ma, mb, msolo;
    CobbaRfState expect_pristine;
    machine_init(&ma, model_by_name("3310"));
    machine_init(&mb, model_by_name("3310"));
    machine_init(&msolo, model_by_name("3310"));
    /* Pristine = post-init image (machine_init installs BTS config after the
     * raw defaults); snapshot B before driving anyone. */
    memcpy(&expect_pristine, &mb.cobba_rf, sizeof expect_pristine);
    drive_rf_traffic(&ma.cobba_rf);
    drive_rf_traffic(&msolo.cobba_rf);
    CHECK("idle machine stays at defaults",
          memcmp(&mb.cobba_rf, &expect_pristine, sizeof expect_pristine) == 0);
    CHECK("driven machine matches solo transcript",
          memcmp(&ma.cobba_rf, &msolo.cobba_rf, sizeof msolo.cobba_rf) == 0);
}

// --- Dct3Machine compatibility wrapper (refactor Phase 10.5a) ----------------
// machine_init() must produce a byte-identical device to a direct mad2_init():
// the wrapper changes the spelling, not the state. Both inits run back to
// back with no RAM bound (init never touches mem — the fixture binds it after),
// so any extra write, skipped default, or reordered assignment fails here.
static void test_machine_wrapper(void) {
    const ModelProfile* prof = model_by_name("3310");
    if (!prof) { printf("  FATAL: model_by_name(3310) returned NULL\n"); exit(2); }
    Mad2 direct;
    Dct3Machine mach;
    mad2_init(&direct, prof);
    machine_init(&mach, prof);
    CHECK("machine_init byte-identical to mad2_init",
          memcmp(&direct, machine_mad2(&mach), sizeof direct) == 0);
    CHECK("machine accessor returns the owned device",
          machine_mad2(&mach) == &mach.mad2);
}

#include "test_mad2_charger.h"
int main(void) {
    printf("=== mad2 device-model unit tests ===\n");
    test_reset_request_is_fail_closed();
    test_machine_wrapper();
    test_flash();
    test_flash_board_pins();
    test_ccont();
    test_nhm5_charger();
    test_battery_connectors();
    test_external_power_reset();
    test_charger_pack_capacity();
    test_genio_chaps_charger();
    test_pcmio_chaps_charger();
    test_nse6_charger();
    test_nse6_acp9();
    test_nse8_charger();
    test_nse8_acp9();
    test_charging_wait_deadline();
    test_lcd();
    test_keypad();
    test_7110_slide();
    test_8810_slide();
    test_cobba_backlight();
    test_mbus();
    test_profile_hal();
    test_5110_donor_network_record();
    test_activity_clock();
    test_t0_reprogram_preserves_irq4();
    test_mad2_timer0();
    test_t0_destination_match();
    test_sleep_rollover();
    test_nested_interrupt_guard();
    test_empty_accessory_connector();
    test_nse5_accessory_adc();
    test_mad2wd1_connector();
    test_nse6_headset();
    test_npm5_headset();
    test_janette_accessory();
    test_genio_janette_accessory();
    test_rm7l_janette_accessory();
    test_ext_eeprom_fsm();
    test_factory_chips();
#ifndef __EMSCRIPTEN__
    test_5110_data_write_filter();
    test_first_op80_producer_observer();
    test_5110_mdisnd_is_diagnostic_only();
#endif
    test_bts_plmn_parse();
    test_sim_auth();
    test_audio_mixer();
    test_independent_buzzer();
    test_dbgcon();
    test_dsp_codeblock();
    test_cobba_rf_defaults();
    test_two_machines_rf_isolation();
    printf("=== %d passed, %d failed ===\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
