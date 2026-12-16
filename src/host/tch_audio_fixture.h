#ifndef DCT3_TCH_AUDIO_FIXTURE_H
#define DCT3_TCH_AUDIO_FIXTURE_H

/* Host-side live-peer GSM-FR fixture/configuration edge.  Radio code receives
 * only an immutable validated frame span; environment and filesystem access
 * stay here. */

#include <stddef.h>
#include <stdint.h>

#define TCH_AUDIO_FIXTURE_FRAME_BYTES 33u
/* 32768 frames ~= 655 s: room for full-album DL fill (tools/take_to_fr.py).
 * Static 1 MB BSS; the loader still rejects truncated final frames. */
#define TCH_AUDIO_FIXTURE_MAX_FRAMES  32768u

int tch_audio_fixture_init(void);
const uint8_t *tch_audio_fixture_frames(void);
unsigned tch_audio_fixture_frame_count(void);
void tch_audio_fixture_reset(void);

/* Only explicit host settings persist. Resolve the supplied SIM identity
 * again for each new destination. The fallback may alias the output. */
int tch_audio_fixture_live_peer_imsi(const char *fallback_imsi,
                                    char *imsi, size_t imsi_cap);
int tch_audio_fixture_live_peer_identity(const char *fallback_imsi,
                                         char *imsi, size_t imsi_cap,
                                         char *smsc, size_t smsc_cap);

#endif /* DCT3_TCH_AUDIO_FIXTURE_H */
