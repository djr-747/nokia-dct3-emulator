/* Link-time test double for the native runner's instruction boundary.
 * Exercise each harness outcome without changing the CPU or flash image. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "harness/harness.h"
#include "machine/machine.h"

extern HarnessStatus __real_harness_observe(HarnessConfig *, Dct3Machine *, DCT3Core *, int64_t);
extern MachineWarmResetResult __real_machine_warm_reset(
    DCT3Core *, Dct3Machine *, const MachineWarmResetHooks *);

static bool reject_reset;

/* Let all five resolved symbols coincide on a separate test machine.
 * A Thumb visit must skip the ARM fatal handler. Neither visit should
 * touch the live step stamp or depend on a running guest. */
static void check_firmware_observation(void)
{
    Dct3Machine *sample = calloc(1, sizeof(*sample));
    if (!sample)
        abort();
    Mad2 *m = &sample->mad2;
    MachineDiag *dg = &sample->diag;
    struct ARMCore cpu = {0};
    const uint32_t pc = 64;
    m->mcu_steps = 17;
    m->rtc_mono = 31;
    m->fw.reboot_fn = m->fw.fatal_handler = m->fw.assert_log = pc | 1u;
    m->fw.reason_setter = m->fw.malloc_fail = pc | 1u;
    cpu.cpsr.t = 1;
    cpu.gprs[0] = 0x12345;
    cpu.gprs[1] = 0x23456;
    cpu.gprs[ARM_LR] = 81;
    cpu.gprs[ARM_SP] = 96;
    cpu.gprs[ARM_PC] = pc + 4;
    uint32_t seen = harness_observe_firmware(sample, &cpu);
    if (seen != pc || !dg->reboot_entry_seen || dg->reboot_entry_lr != 81 ||
        dg->reboot_entry_sp != 96 || dg->reboot_entry_reason != 0x12345 ||
        dg->fatal_lr || dg->assert_w != 1 || dg->assert_ring[0].code != 0x2345 ||
        dg->assert_ring[0].data != 0x3456 || dg->stage_w != 1 ||
        dg->stage_ring[0].reason != 0x45 || dg->heap_fail_count != 1 ||
        dg->heap_fail_first_cyc != 31 || m->mcu_steps != 17)
        abort();

    cpu.cpsr.t = 0;
    cpu.gprs[ARM_PC] = pc + 8;
    cpu.spsr.packed = 0x42;
    seen = harness_observe_firmware(sample, &cpu);
    if (seen != pc || dg->fatal_lr != 81 || dg->fatal_spsr != 0x42 ||
        dg->assert_w != 2 || dg->stage_w != 2 || dg->heap_fail_count != 2 ||
        m->mcu_steps != 17)
        abort();
    free(sample);
}

HarnessStatus __wrap_harness_observe(HarnessConfig *cfg, Dct3Machine *mach,
                                     DCT3Core *core, int64_t step)
{
    HarnessStatus status = __real_harness_observe(cfg, mach, core, step);
    if ((step != 94 && step != 95 && step != 3000 && step != 3001) || status != HARNESS_CONTINUE)
        return status;
    const char *mode = getenv("TEST_NATIVE_STOP");
    if (!mode)
        return status;
    if ((step == 3000 || step == 3001) && !strcmp(mode, "reset"))
        fprintf(stderr, "[stop-test] scan carrier=%u step=%lld\n",
                (unsigned)mach->cobba_rf.bts.scan_cell.arfcn, (long long)step);
    if (step == 3001) {
        if (!strcmp(mode, "reset")) {
            GsmMmNetworkTime fixed = {.year2 = 1, .month = 1, .day = 1};
            uint8_t expected[GSM_MM_INFORMATION_BYTES];
            gsm_mm_build_information(expected, &fixed);
            if (!memcmp(expected, mach->cobba_rf.bts.registration_time_info, sizeof expected))
                fprintf(stderr, "[stop-test] fixed network time after reset\n");
        }
        return status;
    }
    if (step == 94 || step == 95) {
        /* Tag one real call in v5.79 as an observer fixture. Drop the
         * symbol immediately after entry so a reset cannot rearm it.
         * Registers, RAM and the instruction stream remain untouched. */
        if (!strncmp(mode, "strings-", 8)) {
            uint32_t pc = (uint32_t)core->cpu.gprs[15] - (core->cpu.cpsr.t ? 4u : 8u);
            uint32_t *symbol = !strcmp(mode, "strings-wide")
                ? &mach->mad2.fw.w_get_string : &mach->mad2.fw.get_string;
            *symbol = step == 94 ? pc : 0;
        }
        return status;
    }
    fprintf(stderr, "[stop-test] %s at step 3000\n", mode);
    if (!strcmp(mode, "firmware"))
        check_firmware_observation();
    if (!strcmp(mode, "exit"))
        exit(7); /* Exercise the active-run dump fallback. */
    if (!strcmp(mode, "off"))
        return HARNESS_POWERED_OFF;
    if (!strcmp(mode, "fault"))
        return HARNESS_FAULT_HALT;
    if (!strcmp(mode, "dsp"))
        mach->dsp_event_halted = 1;
    if (!strcmp(mode, "reset") || !strcmp(mode, "invalid") || !strcmp(mode, "strings-reset")) {
        reject_reset = !strcmp(mode, "invalid");
        mach->mad2.reset_request = 1;
    }
    return status;
}

void __wrap_harness_fault_report(HarnessConfig *cfg, Dct3Machine *mach,
                                 DCT3Core *core, const char *reason)
{
    (void)cfg;
    (void)mach;
    (void)core;
    (void)reason;
    fprintf(stderr, "[stop-test] fault report\n");
}

MachineWarmResetResult __wrap_machine_warm_reset(
    DCT3Core *core, Dct3Machine *mach, const MachineWarmResetHooks *hooks)
{
    if (reject_reset)
        return MACHINE_WARM_RESET_INVALID;
    return __real_machine_warm_reset(core, mach, hooks);
}
