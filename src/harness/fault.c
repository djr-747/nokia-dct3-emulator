/* Shared execution checks. Only an explicitly requested diagnostic
 * can halt the guest for staying in one block of code. */
#include "harness/harness.h"

HarnessStatus harness_classify(HarnessConfig* cfg, Mad2* m,
                               uint32_t pc, int64_t step) {
    // (1) Deliberate clean power-off — graceful run-end, NOT a fault. Wins over all
    // fault checks (Pitfall 4: never render a fault dump for a deliberate shutdown).
    if (m->power_off) {
        cfg->fault_reason = m->ccont.battery_removed
            ? "POWER-OFF (battery removed)" : "POWER-OFF (clean shutdown, WDT=0)";
        return HARNESS_POWERED_OFF;
    }

    // (2) The NPM-5 charger UI uses the high byte of a saved Thumb
    // return address as a local. Check the address seen by the bus.
    const uint32_t fetch = harness_fetch_address(pc);
    const uint32_t flash_hi = m->model->mem.flash_base + m->model->mem.flash_size;
    if (cfg->wild_pc_armed && step >= cfg->wild_pc_after && fetch >= flash_hi) {
        cfg->fault_reason = "WILD-PC (PC left flash)";
        return HARNESS_FAULT_HALT;
    }

    if (harness_spin_enabled(cfg)) {
        const uint32_t block = fetch & ~63u;
        if (block != cfg->spin_anchor) {
            cfg->spin_anchor = block;
            cfg->spin_count = 0;
        } else if (cfg->spin_count >= cfg->spin_limit) {
            cfg->fault_reason = "SPIN (tight loop)";
            return HARNESS_FAULT_HALT;
        } else {
            ++cfg->spin_count;
        }
    }

    /* Software and watchdog resets belong to the shared machine lifecycle. */
    return HARNESS_CONTINUE;
}
