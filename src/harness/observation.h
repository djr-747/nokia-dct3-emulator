#ifndef DCT3_OBSERVATION_H
#define DCT3_OBSERVATION_H

#include <stdint.h>

/* Per-machine observation request (W2 lean-normal-execution split).
 *
 * One request is resolved at composition time from the existing env-knob
 * table plus scenario-declared needs; producers consult it instead of
 * probing the environment per step.  Absent producers, not muted
 * formatters: with OBSERVE_NONE no session exists and no collector,
 * buffer, or history may be created.
 *
 * The mask groups knobs by producer domain (see observation.c for the
 * knob-to-bit table, mirrored from the W0 inventory).  NATIVE_JOIN has
 * no env knob today: it is set only by an explicit scenario declaration
 * (a future W2 piece wires scenario-declared needs through it).
 */
typedef uint32_t ObservationMask;

typedef enum ObservationFeature {
    OBS_FEATURE_MDI_TRACE = 0,   /* MDILOG=1/2 */
    OBS_FEATURE_MEMLOG,          /* MEMLOG/MEMLOGRD */
    OBS_FEATURE_CALLLOG,         /* CALLLOG */
    OBS_FEATURE_WATCHPOINTS,     /* WATCH/WATCHTAIL/RAMWATCH/EDGES */
    OBS_FEATURE_TRACEPOINTS,     /* CFTRACE/IRQ2/TRACE* */
    OBS_FEATURE_SENDLOG,         /* SENDLOG/SENDLOG_AFTER */
    OBS_FEATURE_TELEMETRY,       /* BRANCHRING/INVARIANT/EVENTLOG/LASTWRITER/TLM_HEAPGUARD */
    OBS_FEATURE_P1_TRACE,        /* DSP54_P1_STREAM_TRACE[_MAX]/MO_TCH_DIAG/NATIVE_D2M_LOG */
    OBS_FEATURE_HPI_REPORT,      /* DSP54_HPI_OBSERVE/REPORT/SHIFT */
    OBS_FEATURE_RF_WINDOWS,      /* DSP54_RF_* windows/CELLWATCH */
    OBS_FEATURE_REPLAY,          /* REPLAY/REPLAYDUR/REPLAYSHOT */
    OBS_FEATURE_CHECKPOINT,      /* checkpoint/replay-sweep outputs */
    OBS_FEATURE_NATIVE_JOIN,  /* native D2M latch+join (scenario-declared only) */
    OBS_FEATURE_IOHIST,     /* end-of-run peripheral histogram (IOHIST/VERBOSE) */
    OBS_FEATURE_REG_CENSUS, /* registration census join (MDILOG/VERBOSE); verdicts+GUI observers */
    OBS_FEATURE_CCONT,      /* serial register traffic and IRQ acknowledgements */
    OBS_FEATURE_DSPIF_LOG,  /* MCU writes to the DSP interface */
    OBS_FEATURE_MMIO_AUDIT, /* offsets served by the RAM backing */
    OBS_FEATURE_DSP_BUS,    /* issuing PC for DSP interface and cell traces */
    OBS_FEATURE_CCONT_WRITES, /* clock sampler, independent of CCLOG */
    OBS_FEATURE_COUNT
} ObservationFeature;

#define OBSERVE_NONE ((ObservationMask)0u)

typedef struct ObservationRequest {
    ObservationMask mask;
    unsigned char has_session;   /* nonzero iff any feature requested */
} ObservationRequest;

void observation_request_init(ObservationRequest *request);
void observation_request_resolve(ObservationRequest *request);
void observation_request_declare(ObservationRequest *request,
                                 ObservationFeature feature);
void observation_request_clear(ObservationRequest *request);
int observation_wants(const ObservationRequest *request,
                      ObservationFeature feature);

#endif
