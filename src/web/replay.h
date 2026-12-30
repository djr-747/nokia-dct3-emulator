/* Private to the WebAssembly entry point. Take a copy of replay inputs
 * at cold boot. A malformed setting must leave the running handset and
 * any already scheduled power key alone. */
#pragma once

#include "host/power_replay.h"

static PowerReplay g_power_replay;

#ifdef DCT3_WEB_COSIM
static uint8_t g_bts_recording[16];
static const uint8_t *g_bts_replay;

/* A local replay can supply the recorded input of the emulated BTS,
 * as on native. No page URL, host file or persistent store is consulted.
 * Reject malformed fixtures instead of running an unrelated session. */
EM_JS(int, web_bts_replay_input, (uint8_t *out, unsigned size), {
    const input = Module['replayBtsRand'];
    if (input === undefined) return 0;
    if (!(input instanceof Uint8Array) || input.length !== size) return -1;
    HEAPU8.set(input, out);
    return 1;
});

#endif

static int web_prepare_replay(void)
{
    PowerReplay plan;
    if (!power_replay_init(&plan, getenv("POWER_ON_AFTER_MS"))) {
        fprintf(stderr, "POWER_ON_AFTER_MS expects 0 to 4294967295 milliseconds\n");
        return -8;
    }
#ifdef DCT3_WEB_COSIM
    int recorded = web_bts_replay_input(g_bts_recording, sizeof g_bts_recording);
    if (recorded < 0) {
        fprintf(stderr, "replayBtsRand expects a 16-byte Uint8Array\n");
        return -6;
    }
    g_bts_replay = recorded ? g_bts_recording : NULL;
#endif
    g_power_replay = plan;
    return 0;
}
