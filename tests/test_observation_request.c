#include "harness/observation.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

static const char *const kAllKnobs[] = {
    "MDILOG", "MEMLOG", "MEMLOGRD", "CALLLOG",
    "WATCH", "WATCHTAIL", "RAMWATCH", "EDGES",
    "EDGE_FROM", "EDGE_TO", "WEDGETRACE",
    "CFTRACE", "IRQ2TRACE", "TRACE", "TRACEFROM", "TRACEN",
    "SENDLOG", "SENDLOG_AFTER",
    "BRANCHRING", "TLM_INVARIANT", "EVENTLOG", "LASTWRITER", "TLM_FREELIST",
    "HEAPGUARD", "TLM_BRANCH", "TLM_EVENT", "TLM_LASTWRITER",
    "DSP54_P1_STREAM_TRACE", "DSP54_P1_STREAM_TRACE_MAX",
    "MO_TCH_DIAG", "NATIVE_D2M_LOG",
    "DSP54_HPI_OBSERVE", "DSP54_HPI_REPORT", "DSP54_HPI_SHIFT",
    "DSP54_COMMLOG", "DSP54_DSPIFAUDIT",
    "DSP54_CELLWATCH", "DSP54_RF_MONITOR", "DSP54_RF_WINDOW",
    "REPLAY", "REPLAYDUR", "REPLAYSHOT",
    "REPLAY_AT", "REPLAY_AFTER", "REPLAY_RUNS", "REPLAY_OUTDIR",
    "IOHIST", "VERBOSE", "CCLOG", "CCONT_WRITE_COUNTS", "DSPIF_LOG", "MMIOAUDIT",
    NULL
};

static void clear_all_knobs(void)
{
    const char *const *k = kAllKnobs;
    while (*k)
        unsetenv(*k++);
}

static void test_empty_env_has_no_session(void)
{
    ObservationRequest r;
    clear_all_knobs();
    observation_request_init(&r);
    assert(r.mask == OBSERVE_NONE && !r.has_session);
    observation_request_resolve(&r);
    assert(r.mask == OBSERVE_NONE && !r.has_session);
    assert(!observation_wants(&r, OBS_FEATURE_MEMLOG));
    assert(!observation_wants(&r, (ObservationFeature)OBS_FEATURE_COUNT));
    assert(!observation_wants(&r, (ObservationFeature)-1));
    assert(!observation_wants(NULL, OBS_FEATURE_MEMLOG));
}

static void test_each_knob_maps_to_its_feature(void)
{
    static const struct { const char *knob; ObservationFeature feature; } map[] = {
        { "MDILOG", OBS_FEATURE_MDI_TRACE },
        { "CCLOG", OBS_FEATURE_CCONT },
        { "CCONT_WRITE_COUNTS", OBS_FEATURE_CCONT_WRITES },
        { "MMIOAUDIT", OBS_FEATURE_MMIO_AUDIT },
        { "DSP54_COMMLOG", OBS_FEATURE_DSP_BUS },
        { "DSP54_DSPIFAUDIT", OBS_FEATURE_DSP_BUS },
        { "DSP54_CELLWATCH", OBS_FEATURE_DSP_BUS },
        { "DSPIF_LOG", OBS_FEATURE_DSPIF_LOG },
        { "MEMLOGRD", OBS_FEATURE_MEMLOG },
        { "CALLLOG", OBS_FEATURE_CALLLOG },
        { "RAMWATCH", OBS_FEATURE_WATCHPOINTS },
        { "IRQ2TRACE", OBS_FEATURE_TRACEPOINTS },
        { "SENDLOG_AFTER", OBS_FEATURE_SENDLOG },
        { "HEAPGUARD", OBS_FEATURE_TELEMETRY },
        { "MO_TCH_DIAG", OBS_FEATURE_P1_TRACE },
        { "DSP54_HPI_SHIFT", OBS_FEATURE_HPI_REPORT },
        { "DSP54_CELLWATCH", OBS_FEATURE_RF_WINDOWS },
        { "REPLAYDUR", OBS_FEATURE_REPLAY },
        { "REPLAY_RUNS", OBS_FEATURE_CHECKPOINT },
        { "IOHIST", OBS_FEATURE_IOHIST },
        { "VERBOSE", OBS_FEATURE_IOHIST },
        { "MDILOG", OBS_FEATURE_REG_CENSUS },
    };
    unsigned i;
    for (i = 0; i < sizeof map / sizeof map[0]; i++) {
        ObservationRequest r;
        clear_all_knobs();
        setenv(map[i].knob, "1", 1);
        observation_request_resolve(&r);
        assert(r.has_session);
        assert(observation_wants(&r, map[i].feature));
    }
    clear_all_knobs();
}

static void test_zero_disables(void)
{
    ObservationRequest r;
    clear_all_knobs();
    setenv("DSP54_COMMLOG", "0", 1);
    setenv("MDILOG", "0", 1);
    setenv("MEMLOG", "", 1);
    observation_request_resolve(&r);
    assert(r.mask == OBSERVE_NONE && !r.has_session);
    setenv("DSP54_DSPIFAUDIT", "0", 1);
    observation_request_resolve(&r);
    assert(observation_wants(&r, OBS_FEATURE_DSP_BUS));
    clear_all_knobs();
}

static void test_declare_and_clear(void)
{
    ObservationRequest r;
    clear_all_knobs();
    observation_request_init(&r);
    /* NATIVE_JOIN has no env knob: scenario-declared only. */
    observation_request_resolve(&r);
    assert(!observation_wants(&r, OBS_FEATURE_NATIVE_JOIN));
    observation_request_declare(&r, OBS_FEATURE_NATIVE_JOIN);
    assert(observation_wants(&r, OBS_FEATURE_NATIVE_JOIN));
    assert(r.has_session);
    observation_request_declare(&r, (ObservationFeature)OBS_FEATURE_COUNT);
    observation_request_declare(NULL, OBS_FEATURE_NATIVE_JOIN);
    assert(observation_wants(&r, OBS_FEATURE_NATIVE_JOIN));
    observation_request_clear(&r);
    assert(r.mask == OBSERVE_NONE && !r.has_session);
    observation_request_resolve(NULL);
    observation_request_clear(NULL);
}

int main(void)
{
    test_empty_env_has_no_session();
    test_each_knob_maps_to_its_feature();
    test_zero_disables();
    test_declare_and_clear();
    printf("observation request: ok\n");
    return 0;
}
