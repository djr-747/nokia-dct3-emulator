#ifndef DSP54_BRIDGE_STARTUP_DIAG_H
#define DSP54_BRIDGE_STARTUP_DIAG_H

#include <stddef.h>

struct Dsp54;
struct Dsp54ImageSpec;

/* Arm the optional HPI observer before lifecycle publishes state=1. */
void dsp54_bridge_arm_hpi_observer(struct Dsp54 *dsp, int log_enabled);

/* Arm startup diagnostics and perform the optional warmup after the bridge
 * has installed its core callbacks and published state=1.  All environment
 * gates and synchronous formatting remain in this lifecycle-owned helper. */
void dsp54_bridge_arm_startup_diagnostics(
    struct Dsp54 *dsp,
    int log_enabled,
    int cosim_enabled,
    int ratio,
    int intvec,
    const struct Dsp54ImageSpec *image,
    const char *program_path,
    size_t program_bytes);

#endif /* DSP54_BRIDGE_STARTUP_DIAG_H */
