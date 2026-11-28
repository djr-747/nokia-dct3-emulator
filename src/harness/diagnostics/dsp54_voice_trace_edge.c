#include "dsp54_voice_trace_edge.h"

#if C54X_DIAGNOSTIC_BUILD

#include <stdio.h>
#include <stdlib.h>

/* Keep this process-local and fixed-size. This edge owns only quota and
 * formatting; C54x callers submit value snapshots after admission. */
static int g_voice_init;
static int g_voice_on;
static unsigned g_voice_max = 256u;
static unsigned long long g_voice_after;
static unsigned g_voice_n[3];
static unsigned long long g_voice_frame_seq;

enum { VOICE_CONFIG, VOICE_FRAME, VOICE_DAC, VOICE_KIND_COUNT };

static int voice_take(unsigned kind, uint64_t host_cycle)
{
    if (!g_voice_init) {
        g_voice_init = 1;
        const char *e = getenv("DSP54_VOICE_TRACE");
        g_voice_on = (e && *e && strtol(e, NULL, 0) != 0) ? 1 : 0;
        e = getenv("DSP54_VOICE_TRACE_MAX");
        if (e && *e) {
            unsigned long n = strtoul(e, NULL, 0);
            if (n) g_voice_max = (unsigned)n;
        }
        e = getenv("DSP54_VOICE_TRACE_AFTER");
        if (e && *e) g_voice_after = strtoull(e, NULL, 0);
    }
    if (!g_voice_on || host_cycle < g_voice_after ||
        kind >= VOICE_KIND_COUNT || g_voice_n[kind] >= g_voice_max)
        return 0;
    ++g_voice_n[kind];
    return 1;
}

int dsp54_diag_voice_trace_edge_config_admit(uint64_t host_cycle)
{
    return voice_take(VOICE_CONFIG, host_cycle);
}

void dsp54_diag_voice_trace_edge_config(
    const Dsp54VoiceChannelSnapshot *channel, uint64_t host_cycle,
    uint64_t rtc_mono, uint64_t dsp_steps, const uint8_t *payload,
    unsigned length)
{
    unsigned n;
    if (!channel) return;
    n = length < 16u ? length : 16u;
    fprintf(stderr, "[dsp54] VOICE NATIVE_CONFIG #%u host=%llu rtc=%llu dsp=%llu "
                    "len=%u raw=", g_voice_n[VOICE_CONFIG],
            (unsigned long long)host_cycle, (unsigned long long)rtc_mono,
            (unsigned long long)dsp_steps, length);
    for (unsigned i = 0; i < n; ++i)
        fprintf(stderr, "%02x", payload ? payload[i] : 0u);
    fprintf(stderr, " gen=%u valid=%u chan=%u tn=%u sub=%u tsc_v=%u arfcn_v=%u\n",
            channel->generation, channel->valid, channel->channel_type,
            channel->tn, channel->subslot, channel->tsc_valid,
            channel->arfcn_valid);
}

int dsp54_diag_voice_trace_edge_frame_admit(uint64_t host_cycle)
{
    return voice_take(VOICE_FRAME, host_cycle);
}

void dsp54_diag_voice_trace_edge_frame(
    const Dsp54VoiceFrameSnapshot *s, uint64_t host_cycle,
    uint64_t rtc_mono, uint64_t dsp_steps, unsigned long long deadline,
    unsigned long long frame_seq)
{
    if (!s) return;
    if (!frame_seq) frame_seq = ++g_voice_frame_seq;
    fprintf(stderr,
            "[dsp54] VOICE FRAME #%u host=%llu rtc=%llu dsp=%llu "
            "deadline=%llu seq=%llu fe=%04x aa=%04x drr=%04x dxr=%04x "
            "route=%04x speech=%04x ctrl=%04x work=%04x owner=%04x "
            "rxptr=%04x txptr=%04x count=%04x ef=%04x "
            "pc=%04x st1=%04x ifr=%04x ifr_known=%04x imr=%04x mode=%04x desc=%04x "
            "rf_frame=%u rf_pos=%u rf_burst=%c pmst=%04x spc0=%04x spc1=%04x dxr1=%04x "
            "bspce0=%04x axr0=%04x bkx0=%04x arr0=%04x bkr0=%04x\n",
            g_voice_n[VOICE_FRAME], (unsigned long long)host_cycle,
            (unsigned long long)rtc_mono, (unsigned long long)dsp_steps,
            deadline, frame_seq, s->fe, s->aa, s->drr, s->dxr, s->route,
            s->speech, s->ctrl, s->work, s->owner, s->rxptr, s->txptr,
            s->count, s->ef, s->pc, s->st1, s->ifr, s->ifr_known, s->imr, s->mode,
            s->desc, s->rf_frame, s->rf_pos, s->rf_burst,
            s->pmst, s->spc0, s->spc1, s->dxr1,
            s->bspce0, s->axr0, s->bkx0, s->arr0, s->bkr0);
}

int dsp54_diag_voice_trace_edge_dac_admit(uint64_t host_cycle)
{
    return voice_take(VOICE_DAC, host_cycle);
}

void dsp54_diag_voice_trace_edge_dac(const Dsp54VoiceDacSnapshot *s,
                                     uint64_t host_cycle,
                                     uint64_t rtc_mono,
                                     uint64_t dsp_steps,
                                     uint16_t value)
{
    if (!s) return;
    fprintf(stderr,
            "[dsp54] VOICE DAC #%u host=%llu rtc=%llu dsp=%llu "
            "pa=21 val=%04x pc=%04x st1=%04x ifr=%04x ifr_known=%04x imr=%04x "
            "fe=%04x aa=%04x mode=%04x desc=%04x\n",
            g_voice_n[VOICE_DAC], (unsigned long long)host_cycle,
            (unsigned long long)rtc_mono, (unsigned long long)dsp_steps,
            value, s->pc, s->st1, s->ifr, s->ifr_known, s->imr, s->fe, s->aa, s->mode,
            s->desc);
}

#else

int dsp54_diag_voice_trace_edge_config_admit(uint64_t host_cycle)
{
    (void)host_cycle;
    return 0;
}

void dsp54_diag_voice_trace_edge_config(
    const Dsp54VoiceChannelSnapshot *channel, uint64_t host_cycle,
    uint64_t rtc_mono, uint64_t dsp_steps, const uint8_t *payload,
    unsigned length)
{
    (void)channel;
    (void)host_cycle;
    (void)rtc_mono;
    (void)dsp_steps;
    (void)payload;
    (void)length;
}

int dsp54_diag_voice_trace_edge_frame_admit(uint64_t host_cycle)
{
    (void)host_cycle;
    return 0;
}

void dsp54_diag_voice_trace_edge_frame(
    const Dsp54VoiceFrameSnapshot *snapshot, uint64_t host_cycle,
    uint64_t rtc_mono, uint64_t dsp_steps, unsigned long long deadline,
    unsigned long long frame_seq)
{
    (void)snapshot;
    (void)host_cycle;
    (void)rtc_mono;
    (void)dsp_steps;
    (void)deadline;
    (void)frame_seq;
}

int dsp54_diag_voice_trace_edge_dac_admit(uint64_t host_cycle)
{
    (void)host_cycle;
    return 0;
}

void dsp54_diag_voice_trace_edge_dac(const Dsp54VoiceDacSnapshot *snapshot,
                                     uint64_t host_cycle,
                                     uint64_t rtc_mono,
                                     uint64_t dsp_steps,
                                     uint16_t value)
{
    (void)snapshot;
    (void)host_cycle;
    (void)rtc_mono;
    (void)dsp_steps;
    (void)value;
}

#endif
