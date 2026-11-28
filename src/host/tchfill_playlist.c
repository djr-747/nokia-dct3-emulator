// TCHFILL_FR playback-list loader — host-edge adapter for the gsm-radio TCH
// filler (see host/tchfill_playlist.h).  gsm-radio is libc- and
// file-scope-state-prohibited, so the environment/file/logging need and the
// cached frames live here; radio code only reads the count and copies frames
// over the seam.  The load is process-local, never serialized; playback
// position stays FN-derived in radio code ((fn >> 2) % count), so replays
// and snapshots remain deterministic without storing position here.

#include "host/tchfill_playlist.h"

#include <stdio.h>
#include <stdlib.h>

static uint8_t s_frames[TCHFILL_FR_MAX][TCHFILL_FR_FRAME];
static unsigned s_count;
static int s_tried;

unsigned tchfill_playlist_count(void)
{
    if (!s_tried) {
        const char *path = getenv("TCHFILL_FR");
        FILE *f;
        size_t n = 0u;
        s_tried = 1;
        if (path && *path && (f = fopen(path, "rb")) != NULL) {
            n = fread(s_frames, TCHFILL_FR_FRAME, TCHFILL_FR_MAX, f);
            fclose(f);
        }
        s_count = (unsigned)n;
        /* One line so a GUI/headless run can prove which downlink speech
         * source is on air: silence fixture vs playlist file. */
        if (s_count)
            fprintf(stderr, "[tchfill] playlist %u frames from %s\n",
                    s_count, path ? path : "(null)");
        else
            fprintf(stderr, "[tchfill] playlist off (TCHFILL_FR %s)\n",
                    path && *path ? "unreadable" : "unset");
    }
    return s_count;
}

int tchfill_playlist_frame(unsigned idx, void *out)
{
    if (idx >= tchfill_playlist_count() || !out)
        return 0;
    const uint8_t *src = s_frames[idx];
    for (unsigned i = 0; i < TCHFILL_FR_FRAME; ++i)
        ((uint8_t *)out)[i] = src[i];
    return 1;
}

void tchfill_playlist_drop(void)
{
    s_tried = 0;
    s_count = 0u;
}