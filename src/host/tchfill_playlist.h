#pragma once

#include <stdint.h>

// TCHFILL_FR diagnostic-playlist adapter (src/host/tchfill_playlist.c).
// gsm-radio is libc- AND file-scope-state-prohibited, so the env/file/stdio
// loader and the cached frames live at the host edge; radio code only reads
// the count and copies frames over the seam.
#define TCHFILL_FR_FRAME 33u   // GSM 06.10 GSM-FR RTP packing (tools/fr_pack.py)
#define TCHFILL_FR_MAX   2048u

// Load the TCHFILL_FR file's concatenated GSM-FR frames once (cached); returns
// the frame count.  0 = playlist absent/unreadable (fail closed to silence).
unsigned tchfill_playlist_count(void);

// Copy frame idx into out (TCHFILL_FR_FRAME bytes).  1 on success, 0 when the
// playlist is absent or idx out of range.
int tchfill_playlist_frame(unsigned idx, void *out);

// Drop the cached load so the next count/frame re-reads the environment
// (tests stage a fixture after earlier calls cached the default).
void tchfill_playlist_drop(void);