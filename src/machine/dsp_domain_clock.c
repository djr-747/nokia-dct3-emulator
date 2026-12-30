/* Read clocks on their owning side of the DSP domain. The completed
 * frontiers are shared. Issued and executing sequences are private. */
#include "machine/dsp_domain.h"
#include "machine/machine.h"
#include "machine/dsp_domain_runtime.h"

uint64_t dsp_domain_issued_step(const struct Dct3Machine *mach)
{
    const DspDomainRun *run = mach->domain_rt;
    if (run && run->services_valid)
        return run->frontier_base + run->issued;
    return mach->mad2.dsp_steps;
}

uint64_t dsp_domain_grant_mcu_step(const struct Dct3Machine *mach)
{
    const DspDomainRun *run = mach->domain_rt;
    if (run && run->services_valid)
        return run->first_mcu_step + (run->exec_seq - run->first_grant);
    return mach->mad2.mcu_steps;
}

uint64_t dsp_domain_frontier(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach || !mach->domain_rt) return 0;
    run = mach->domain_rt;
    if (!run->worker) return 0;
    return __atomic_load_n(&run->frontier, __ATOMIC_ACQUIRE);
}

uint64_t dsp_domain_causal_horizon(struct Dct3Machine *mach)
{
    DspDomainRun *run;
    if (!mach) return 0;
    run = mach->domain_rt;
    if (!run || !run->worker) {
        /* Inline execution applies every event synchronously, so the
         * horizon is the owner's current emulated time. */
        return mach->mad2.rtc_mono;
    }
    return __atomic_load_n(&run->frontier_rtc, __ATOMIC_ACQUIRE);
}
