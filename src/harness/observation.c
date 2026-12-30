#include "harness/observation.h"

#include <stdlib.h>
#include <string.h>

/* Single env-read point for observation requests.  Knob spellings match
 * tools/boot_trace_config.c; a knob counts as requested when present with
 * a non-empty value other than "0".  Called once at composition; never on
 * any hot path. */

static int knob_on(const char *name)
{
    const char *v = getenv(name);
    return v && v[0] && !(v[0] == '0' && v[1] == '\0');
}

static int knob_any_on(const char *const *names)
{
    while (*names) {
        if (knob_on(*names))
            return 1;
        names++;
    }
    return 0;
}

static const char *const k_mdi[] = {
    "MDILOG", NULL
};
static const char *const k_memlog[] = {
    "MEMLOG", "MEMLOGRD", NULL
};
static const char *const k_calllog[] = {
    "CALLLOG", NULL
};
static const char *const k_watch[] = {
    "WATCH", "WATCHTAIL", "RAMWATCH", "EDGES",
    "EDGE_FROM", "EDGE_TO", "WEDGETRACE", NULL
};
static const char *const k_tracepoints[] = {
    "CFTRACE", "IRQ2TRACE", "TRACE", "TRACEFROM", "TRACEN", NULL
};
static const char *const k_sendlog[] = {
    "SENDLOG", "SENDLOG_AFTER", NULL
};
static const char *const k_telemetry[] = {
    "BRANCHRING", "TLM_INVARIANT", "EVENTLOG", "LASTWRITER", "TLM_FREELIST",
    "HEAPGUARD", "TLM_BRANCH", "TLM_EVENT", "TLM_LASTWRITER", NULL
};
static const char *const k_p1_trace[] = {
    "DSP54_P1_STREAM_TRACE", "DSP54_P1_STREAM_TRACE_MAX",
    "MO_TCH_DIAG", "NATIVE_D2M_LOG", NULL
};
static const char *const k_hpi[] = {
    "DSP54_HPI_OBSERVE", "DSP54_HPI_REPORT", "DSP54_HPI_SHIFT", NULL
};
static const char *const k_rf_windows[] = {
    "DSP54_CELLWATCH", "DSP54_RF_MONITOR", "DSP54_RF_WINDOW", NULL
};
static const char *const k_replay[] = {
    "REPLAY", "REPLAYDUR", "REPLAYSHOT", NULL
};
static const char *const k_checkpoint[] = {
    "REPLAY_AT", "REPLAY_AFTER", "REPLAY_RUNS", "REPLAY_OUTDIR", NULL
};
static const char *const k_iohist[] = {
    "IOHIST", "VERBOSE", NULL
};
static const char *const k_regcensus[] = {
    "MDILOG", "VERBOSE", NULL
};

void observation_request_init(ObservationRequest *request)
{
    if (!request)
        return;
    request->mask = OBSERVE_NONE;
    request->has_session = 0;
}

void observation_request_resolve(ObservationRequest *request)
{
    if (!request)
        return;
    request->mask = OBSERVE_NONE;
    if (knob_any_on(k_mdi))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_MDI_TRACE;
    if (knob_any_on(k_memlog))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_MEMLOG;
    if (knob_any_on(k_calllog))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_CALLLOG;
    if (knob_any_on(k_watch))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_WATCHPOINTS;
    if (knob_any_on(k_tracepoints))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_TRACEPOINTS;
    if (knob_any_on(k_sendlog))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_SENDLOG;
    if (knob_any_on(k_telemetry))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_TELEMETRY;
    if (knob_any_on(k_p1_trace))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_P1_TRACE;
    if (knob_any_on(k_hpi))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_HPI_REPORT;
    if (knob_any_on(k_rf_windows))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_RF_WINDOWS;
    if (knob_any_on(k_replay))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_REPLAY;
    if (knob_any_on(k_checkpoint))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_CHECKPOINT;
    if (knob_on("DSPIF_LOG"))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_DSPIF_LOG;
    /* The interface audit tests presence and the comm trace parses a level. */
    const char *comm = getenv("DSP54_COMMLOG");
    if ((comm && atoi(comm)) || getenv("DSP54_DSPIFAUDIT") || getenv("DSP54_CELLWATCH"))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_DSP_BUS;
    if (knob_on("MMIOAUDIT"))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_MMIO_AUDIT;
    if (knob_on("CCONT_WRITE_COUNTS"))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_CCONT_WRITES;
    if (knob_on("CCLOG"))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_CCONT;
    if (knob_any_on(k_iohist))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_IOHIST;
    if (knob_any_on(k_regcensus))
        request->mask |= (ObservationMask)1u << OBS_FEATURE_REG_CENSUS;
    request->has_session = request->mask != OBSERVE_NONE;
}

void observation_request_declare(ObservationRequest *request,
                                 ObservationFeature feature)
{
    if (!request || feature < 0 ||
        (unsigned)feature >= (unsigned)OBS_FEATURE_COUNT)
        return;
    request->mask |= (ObservationMask)1u << (unsigned)feature;
    request->has_session = 1;
}

void observation_request_clear(ObservationRequest *request)
{
    observation_request_init(request);
}

int observation_wants(const ObservationRequest *request,
                      ObservationFeature feature)
{
    if (!request || feature < 0 ||
        (unsigned)feature >= (unsigned)OBS_FEATURE_COUNT)
        return 0;
    return (request->mask &
            ((ObservationMask)1u << (unsigned)feature)) != 0u;
}
