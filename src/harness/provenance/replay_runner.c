// Per-step REPLAY timeline drive (Phase-2 L).  See
// src/harness/provenance/replay_runner.h for the context contract.
#include "harness/provenance/replay_runner.h"

#include <string.h>

int replay_resolve_key(ReplayEvt *event, const char *name, const ModelProfile *model,
                       const KeyLine *(*keyline)(const ModelProfile *, int))
{
    static const struct { const char* n; int id; } KIDMAP[] = {
        {"0",KK_0},{"1",KK_1},{"2",KK_2},{"3",KK_3},{"4",KK_4},{"5",KK_5},
        {"6",KK_6},{"7",KK_7},{"8",KK_8},{"9",KK_9},{"*",KK_STAR},{"#",KK_HASH},
        {"up",KK_UP},{"down",KK_DOWN},{"soft1",KK_SOFT1},{"soft2",KK_SOFT2},
        {"menu",KK_SOFT1},{"c",KK_SOFT2},{"names",KK_SOFT2},{"send",KK_SEND},{"end",KK_END},
    };
    if (!strcmp(name, "wait") || !strcmp(name, "pwr") || !strcmp(name, "off"))
        return 1;
    // Use the default profile only for a recording without a board.
    // A missing switch on a known handset must stay unconnected.
    if (!model)
        model = model_default();
    for (size_t i = 0; i < sizeof KIDMAP / sizeof *KIDMAP; ++i) {
        if (strcmp(KIDMAP[i].n, name))
            continue;
        const int id = KIDMAP[i].id;
        event->roller = model_roller_direction(model, id);
        if (event->roller)
            return 1;
        const KeyLine *line = keyline(model, id);
        if (!line || line->special)
            return 0;
        event->row = line->row;
        event->col = line->col;
        event->matrix = 1;
        return 1;
    }
    return 0;
}

const char *replay_runner_step(ReplayRunnerCtx *ctx)
{
    return provenance_timeline_step(ctx->tl, ctx->mach, ctx->roller_phase, ctx->steps,
                                    ctx->chain, ctx->chain_enabled,
                                    ctx->gates, ctx->core,
                                    ctx->serving_read,
                                    ctx->serving_expected,
                                    ctx->lcd_envelope,
                                    ctx->lcd_home_menu);
}
