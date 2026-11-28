#include "dsp54_sync_probe.h"

#if C54X_DIAGNOSTIC_BUILD
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DSP54_SYNC_AT_MAX 8u
static int g_sync_init;
static uint64_t g_sync_at[DSP54_SYNC_AT_MAX];
static unsigned g_sync_n;
static unsigned char g_sync_done[DSP54_SYNC_AT_MAX];
static const void *g_sync_identity;
static uint64_t g_sync_last_host;
static int g_sync_obs_unlocked;

static void sync_init(void)
{
    const char *p;
    unsigned malformed = 0u;
    unsigned truncated = 0u;

    if (g_sync_init)
        return;
    g_sync_init = 1;
    p = getenv("DSP54_SYNC_AT");
    {
        const char *obs = getenv("DSP54_PRIVATE_OBS");
        g_sync_obs_unlocked = obs && *obs && strtol(obs, NULL, 0) != 0;
    }
    while (p && *p) {
        char *end;
        uint64_t at;

        errno = 0;
        at = strtoull(p, &end, 0);

        if (*p == ',') {
            malformed = 1u;
            ++p;
            continue;
        }
        if (end == p || errno == ERANGE) {
            malformed = 1u;
            while (*p && *p != ',')
                ++p;
        } else {
            if (g_sync_n < DSP54_SYNC_AT_MAX)
                g_sync_at[g_sync_n++] = at;
            else
                truncated = 1u;
            p = end;
        }
        if (*p == ',')
            ++p;
    }
    if (malformed)
        fprintf(stderr, "[dsp54] SYNC ignored malformed DSP54_SYNC_AT token(s)\n");
    if (truncated)
        fprintf(stderr, "[dsp54] SYNC kept first %u DSP54_SYNC_AT token(s)\n",
                DSP54_SYNC_AT_MAX);
}

int dsp54_sync_probe_enabled(void)
{
    sync_init();
    return g_sync_n != 0;
}

void dsp54_sync_probe_reset(void)
{
    memset(g_sync_done, 0, sizeof g_sync_done);
    g_sync_identity = NULL;
    g_sync_last_host = 0;
}

int dsp54_sync_probe_due(uint64_t host_cycle, const void *identity,
                         uint64_t *target)
{
    unsigned i;

    sync_init();
    if (!g_sync_n)
        return 0;
    if (g_sync_identity != identity || host_cycle < g_sync_last_host) {
        memset(g_sync_done, 0, sizeof g_sync_done);
        g_sync_identity = identity;
    }
    g_sync_last_host = host_cycle;
    for (i = 0; i < g_sync_n; ++i) {
        if (g_sync_done[i] || host_cycle < g_sync_at[i])
            continue;
        g_sync_done[i] = 1;
        if (target)
            *target = g_sync_at[i];
        return 1;
    }
    return 0;
}

void dsp54_sync_probe_emit(uint64_t target, uint64_t host_cycle,
                           uint64_t dsp_steps, uint32_t insn_count,
                           int core_present, uint16_t pc, uint16_t sp,
                           uint16_t st1, uint16_t ifr, uint16_t ifr_known,
                           unsigned stage,
                           uint16_t p04, unsigned p29)
{
    if (!core_present || !g_sync_obs_unlocked) {
        fprintf(stderr,
                "[dsp54] SYNC sample=start-of-slice target=%llu host=%llu "
                "dsp=%llu insn=%u core=%s stage=%u p04=%04x p29=%u\n",
                (unsigned long long)target,
                (unsigned long long)host_cycle,
                (unsigned long long)dsp_steps, insn_count,
                core_present ? "private-obs-locked" : "unavailable", stage,
                p04, p29);
        return;
    }
    fprintf(stderr,
            "[dsp54] SYNC sample=start-of-slice target=%llu host=%llu "
            "dsp=%llu insn=%u pc=%04x sp=%04x intm=%u ifr=%04x ifr_known=%04x stage=%u "
            "p04=%04x p29=%u\n",
            (unsigned long long)target,
            (unsigned long long)host_cycle,
            (unsigned long long)dsp_steps, insn_count, pc, sp,
            (unsigned)((st1 >> 11) & 1u), ifr, ifr_known, stage, p04, p29);
}
#endif
