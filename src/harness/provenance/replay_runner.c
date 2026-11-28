// Per-step REPLAY timeline drive (Phase-2 L).  See
// src/harness/provenance/replay_runner.h for the context contract.
#include "harness/provenance/replay_runner.h"

const char *replay_runner_step(ReplayRunnerCtx *ctx)
{
    return provenance_timeline_step(ctx->tl, ctx->mad2, ctx->steps,
                                    ctx->chain, ctx->chain_enabled,
                                    ctx->gates, ctx->core,
                                    ctx->serving_read,
                                    ctx->serving_expected,
                                    ctx->lcd_envelope,
                                    ctx->lcd_home_menu);
}
