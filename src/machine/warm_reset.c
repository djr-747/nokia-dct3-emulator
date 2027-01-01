/* CPU-facing warm-reset orchestration. Kept separate from machine.c so
 * lightweight MAD2 tests retain their CPU-free link closure. */
#include "machine/machine.h"
#include "machine/dsp_domain.h"
#include "machine/warm_reset_internal.h"
#include "dsp/c54x/mad2_dsp_c54x.h"
#include "dsp/mdi/mdi_trace.h"
#include "harness/d2m_observe.h"

#include <string.h>

MachineWarmResetResult machine_warm_reset(DCT3Core *core, Dct3Machine *mach,
                                          const MachineWarmResetHooks *hooks) {
    MachineWarmResetCapsule capsule;
    const ModelProfile *profile;
    const DspOps *dsp;
    void *backend;

    if (!core || !core->ram || !mach) return MACHINE_WARM_RESET_INVALID;
    if (!mach->mad2.reset_request) return MACHINE_WARM_RESET_NONE;
    /* T5d-2: a windowed worker must be fully caught up before any
     * reset rebuild touches domain state. */
    if (dsp_domain_sync_reason(mach, DSP_SYNC_WARM_RESET) != 0) return MACHINE_WARM_RESET_INVALID;
    if (!mach->mad2.model || !mach->mad2.model->mem.flash_base ||
        mach->mad2.model->mem.flash_base > DCT3_RAM_SIZE ||
        mach->mad2.model->mem.flash_size >
            DCT3_RAM_SIZE - mach->mad2.model->mem.flash_base ||
        mach->mad2.model->mem.boot_entry >= DCT3_RAM_SIZE)
        return MACHINE_WARM_RESET_INVALID;

    const WatchdogSource watchdog = mach->mad2.wdt.tripped;
    const bool software = !watchdog && !mach->mad2.power_off &&
                          mach->mad2.reset_request == MAD2_RESET_SOFTWARE;
    const uint8_t power_key = mach->mad2.ccont.int_lines & CCONT_BOOT_PWRONX;
    const bool service_mode = mach->mad2.wdt.service_mode;
    profile = mach->mad2.model;
    dsp = machine_active_dsp(mach);
    backend = mach->mad2.dsp_backend;
#if DCT3_HAS_C54X
    const bool power_cycle = mach->mad2.power_off || watchdog == WDT_CCONT;
    if (dsp == &mad2_dsp_c54x &&
        !mad2_dsp_c54x_can_warm_reset(backend))
        return MACHINE_WARM_RESET_INVALID;
#endif

    machine_save_external_eeprom(mach, &capsule.eeprom);
    machine_save_sim_tray(mach, &capsule.sim);
#ifdef DCT3_NME3
    if (model_has_rte2hj(profile)) {
        capsule.retain_cell = software;
        rte2hj_save(&mach->mad2.mbus.handset, &capsule.handset, mach->mad2.rtc_mono, software);
    }
#endif
    capsule.diag = mach->diag;
    capsule.runtime_identity = mach->runtime_identity;
    capsule.fw = mach->mad2.fw;
    /* This boundary rebuilds MAD2 and resets its DSP. ExtSysResetX also
     * resets the external flash; preserve its persistent array and OTP. */
    if (flash_set_reset(&mach->mad2.flash, core->ram, DCT3_RAM_MASK,
                         mach->mad2.rtc_mono, 1) != 0)
        return MACHINE_WARM_RESET_INVALID;
    capsule.flash = mach->mad2.flash;
    if (flash_rebase_time(&capsule.flash, 0) != 0)
        return MACHINE_WARM_RESET_INVALID;

    /* Consume before callbacks so reentrant/polled frontends cannot double
     * apply this reset. Preserve flash and all RAM at/above flash_base. */
    mach->mad2.reset_request = 0;
    dct3_core_reset(core);
    /* RAMSelX remains powered across a software reset. Firmware owns
     * the saved reason, exception context and restart counters there. */
    uint32_t clear_end = profile->mem.flash_base;
    if (software && clear_end > DCT3_ARM_SRAM_BASE)
        clear_end = DCT3_ARM_SRAM_BASE;
    memset(core->ram, 0, clear_end);
    core->last_swi = core->last_stub = core->last_illegal = 0;
    core->swi_count = core->stub_count = core->illegal_count = 0;
    machine_warm_reset_rebuild(mach, backend, &capsule);
    mach->mad2.wdt.service_mode = service_mode;
    if (watchdog) mach->mad2.reset_ctrl = MAD2_RESET_WATCHDOG;
    if (software) {
        mach->mad2.reset_ctrl = MAD2_RESET_SOFTWARE;
        // Preserve a pending PWRONX indication without creating a key press.
        mach->mad2.keypad.boot_power_hold = 0;
        mach->mad2.ccont.int_lines &= (uint8_t)~CCONT_BOOT_PWRONX;
        mach->mad2.ccont.int_lines |= power_key;
    }
#if DCT3_HAS_C54X
    if (dsp == &mad2_dsp_c54x) {
        DspTickServices tick_services = machine_dsp_tick_services(mach);
        Dsp54MachineStamp stamp = {mach->mad2.rtc_mono,
                                   mach->mad2.dsp_steps};
        native_d2m_observer_invalidate_snapshot(mach);
        if (power_cycle)
            mad2_dsp_c54x_power_cycle(backend, &tick_services, stamp);
        else
            mad2_dsp_c54x_warm_reset(backend, &tick_services, stamp, 0xFF80u);
        if (mach->runtime_identity.has_cobba_serial)
            machine_bind_cobba_serial(mach);
    }
#endif
    /* The NATIVE_JOIN subscription is run-scoped, not reset-scoped: preserve
     * the composition choice across the observer rebuild. */
    int d2m_poll_enabled = mach->native_d2m.poll_enabled;
    native_d2m_observer_reset(&mach->native_d2m);
    mach->mcu_mdi_trace = (MdiTrace){0};
    memset(mach->bus.ccont_writes, 0, sizeof mach->bus.ccont_writes);
    mach->native_d2m.poll_enabled = d2m_poll_enabled;
    mdi_gsm_reset(&mach->mdi_gsm);
    mach->mad2.mem = core->ram;
    mach->mad2.mem_mask = DCT3_RAM_MASK;
    if (dsp && dsp->inspect_event) {
        /* The event backend retains its worker across the rebuild. Reset its
         * loader, mailbox and radio state against the new machine epoch. */
        mach->dsp_svc_valid = 0;
        machine_dsp_backend_reset(mach, dsp);
    }
    dct3_set_io_hooks(core, mach, profile->mem.io_lo, profile->mem.io_hi,
                      mad2_read, mad2_write);
    dct3_set_io_range2(core, profile->mem.flash_base,
                       profile->mem.flash_base + profile->mem.flash_size);
    dct3_set_io2_fetch_hook(core, mach, machine_flash_fetch_words);
    dct3_set_bus_timing(core, profile->board.timing);
    dct3_boot_at(core, profile->mem.boot_entry);
#if DCT3_HAS_C54X
    if (dsp == &mad2_dsp_c54x) machine_project_dsp_tick_services(mach);
#endif
    if (hooks && hooks->new_boot) hooks->new_boot(hooks->opaque);
    if (hooks && hooks->rebind) hooks->rebind(hooks->opaque, core, mach);
    return MACHINE_WARM_RESET_DONE;
}
