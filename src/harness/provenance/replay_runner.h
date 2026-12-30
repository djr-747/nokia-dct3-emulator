// Per-step REPLAY timeline drive (Phase-2 L): the remaining replay
// runner body in the frontend, now beside the provenance engine that
// owns the timeline.  The tool populates the runner context from its
// own run state (this TU never includes a tools/ header).
#ifndef DCT3_HARNESS_REPLAY_RUNNER_H
#define DCT3_HARNESS_REPLAY_RUNNER_H

#include <stdint.h>

#include "core/dct3_core.h"
#include "harness/mixed_chain.h"
#include "harness/provenance/provenance.h"
#include "hw/mad2/mad2.h"

/* One step of replay drive.  Mirrors provenance_timeline_step; the
 * serving/LCD observers stay frontend-owned callbacks.  Returns NULL
 * to continue, or a static stop-reason string (caller breaks). */
typedef struct ReplayRunnerCtx {
    ProvenanceTimeline *tl;
    Dct3Machine *mach;
    uint8_t *roller_phase;
    long steps;
    GsmMixedChain *chain;
    int chain_enabled;
    const ProvenanceTimelineGates *gates;
    DCT3Core *core;
    uint8_t (*serving_read)(DCT3Core *core);
    uint8_t serving_expected;
    int (*lcd_envelope)(const Mad2 *mad2);
    int (*lcd_home_menu)(const Mad2 *mad2);
} ReplayRunnerCtx;

// Resolve a name into a zeroed event. Recorded matrix coordinates take priority.
int replay_resolve_key(ReplayEvt *event, const char *name, const ModelProfile *model,
                       const KeyLine *(*keyline)(const ModelProfile *, int));
const char *replay_runner_step(ReplayRunnerCtx *ctx);

#endif /* DCT3_HARNESS_REPLAY_RUNNER_H */
