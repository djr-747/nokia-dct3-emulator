#include "harness/diagnostics/dsp54_sync_probe.h"

#if C54X_DIAGNOSTIC_BUILD
#include "dsp54_bridge_diag.h"
#include "dct3_dsp54.h"
#include <string.h>

void dsp54_sync_probe_tick(uint64_t host_cycle, uint64_t dsp_steps,
                           const void *identity, const struct Dsp54 *dsp,
                           unsigned stage, uint16_t p04, unsigned p29)
{
    uint64_t target;

    while (dsp54_sync_probe_due(host_cycle, identity, &target)) {
        Dsp54Status st;

        memset(&st, 0, sizeof st);
        if (dsp)
            dsp54_diag_status(dsp, &st);
        dsp54_sync_probe_emit(target, host_cycle, dsp_steps,
                              dsp54_insn_count(dsp), dsp != NULL, st.pc,
                              st.sp, st.st1, st.ifr, st.ifr_known, stage, p04, p29);
    }
}
#endif
