#pragma once

// Regression probe: Mad2 * smuggled back into the DspOps vtable plus an
// old-style parallel _host hook. Rule dsp-ops-no-mad2 must reject this.
struct Mad2;
struct DspHost;
typedef struct DspOps {
    const char* name;
    int (*read)(struct Mad2* m);
    void (*tick)(void* ctx, struct DspHost* host);
} DspOps;
