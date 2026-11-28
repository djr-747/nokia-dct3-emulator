/* Native C54x scheduler boundary: intentionally exposes no hardware layout. */
#pragma once

#include "dsp/host/dsp_services.h"

void c54x_native_tick_fast(void *ctx, const DspTickServices *svc);

/* Caller has completed all issued work. Unknown/no-core state and actual
 * raw MCU-memory port effects require exact instruction grants. */
int c54x_parallel_memory_safe(void *ctx);
