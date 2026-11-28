/* Opt-in diagnostic join between the host clock and the C54x timeline. */
#ifndef DSP54_SYNC_PROBE_H
#define DSP54_SYNC_PROBE_H

#include <stdint.h>

struct Dsp54;

#if C54X_DIAGNOSTIC_BUILD
int dsp54_sync_probe_enabled(void);
int dsp54_sync_probe_due(uint64_t host_cycle, const void *identity,
                         uint64_t *target);
void dsp54_sync_probe_emit(uint64_t target, uint64_t host_cycle,
                           uint64_t dsp_steps, uint32_t insn_count,
                           int core_present, uint16_t pc, uint16_t sp,
                           uint16_t st1, uint16_t ifr, uint16_t ifr_known,
                           unsigned stage,
                           uint16_t p04, unsigned p29);
void dsp54_sync_probe_reset(void);

/* C54x-side read-only bridge glue.  The parser/logger remains at the
 * diagnostics edge; this function only samples existing core accessors after
 * a threshold is admitted. */
void dsp54_sync_probe_tick(uint64_t host_cycle, uint64_t dsp_steps,
                           const void *identity, const struct Dsp54 *dsp,
                           unsigned stage, uint16_t p04, unsigned p29);
static inline void dsp54_sync_probe_tick_if_enabled(
    uint64_t host_cycle, uint64_t dsp_steps, const void *identity,
    const struct Dsp54 *dsp, unsigned stage, uint16_t p04, unsigned p29)
{
    static int active = -1;

    if (active < 0)
        active = dsp54_sync_probe_enabled();
    if (active)
        dsp54_sync_probe_tick(host_cycle, dsp_steps, identity, dsp, stage,
                              p04, p29);
}
#else
static inline int dsp54_sync_probe_enabled(void)
{
    return 0;
}
static inline int dsp54_sync_probe_due(uint64_t host_cycle,
                                       const void *identity,
                                       uint64_t *target)
{
    (void)host_cycle;
    (void)identity;
    (void)target;
    return 0;
}
static inline void dsp54_sync_probe_emit(uint64_t target, uint64_t host_cycle,
                                         uint64_t dsp_steps,
                                         uint32_t insn_count, int core_present,
                                         uint16_t pc, uint16_t sp,
                                         uint16_t st1, uint16_t ifr, uint16_t ifr_known,
                                         unsigned stage, uint16_t p04,
                                         unsigned p29)
{
    (void)target;
    (void)host_cycle;
    (void)dsp_steps;
    (void)insn_count;
    (void)core_present;
    (void)pc;
    (void)sp;
    (void)st1;
    (void)ifr;
    (void)ifr_known;
    (void)stage;
    (void)p04;
    (void)p29;
}
static inline void dsp54_sync_probe_reset(void) {}
static inline void dsp54_sync_probe_tick(uint64_t host_cycle,
                                          uint64_t dsp_steps,
                                          const void *identity,
                                          const struct Dsp54 *dsp,
                                          unsigned stage, uint16_t p04,
                                          unsigned p29)
{
    (void)host_cycle;
    (void)dsp_steps;
    (void)identity;
    (void)dsp;
    (void)stage;
    (void)p04;
    (void)p29;
}
static inline void dsp54_sync_probe_tick_if_enabled(uint64_t host_cycle,
                                                     uint64_t dsp_steps,
                                                     const void *identity,
                                                     const struct Dsp54 *dsp,
                                                     unsigned stage,
                                                     uint16_t p04,
                                                     unsigned p29)
{
    (void)host_cycle;
    (void)dsp_steps;
    (void)identity;
    (void)dsp;
    (void)stage;
    (void)p04;
    (void)p29;
}
#endif

#endif
