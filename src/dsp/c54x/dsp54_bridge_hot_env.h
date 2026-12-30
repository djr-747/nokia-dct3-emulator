#ifndef DSP54_BRIDGE_HOT_ENV_H
#define DSP54_BRIDGE_HOT_ENV_H

#include "dsp/host/dsp54_bridge_inputs.h"

/* Process-local options and counters, excluded from snapshots. */
extern Dsp54HotEnv g_hot_env;
void hot_env_lazy(void);

/* FCCH-inject arm transitions shared by the tick and the focused unit test:
 * due() is the exact arm predicate, fired() advances one-shot/EVERY. */
int dsp54_fcch_inject_due(const Dsp54HotEnv *env, uint64_t dsp_steps);
void dsp54_fcch_inject_fired(Dsp54HotEnv *env, uint64_t dsp_steps);

#endif
