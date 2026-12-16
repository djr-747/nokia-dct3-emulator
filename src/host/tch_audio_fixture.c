#include "host/tch_audio_fixture.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t s_frames[TCH_AUDIO_FIXTURE_MAX_FRAMES]
                      [TCH_AUDIO_FIXTURE_FRAME_BYTES];
static unsigned s_count;
static int s_tried;
static int s_identity_tried;
static char s_imsi_override[32];
static char s_smsc[32];

/* First GSM-FR frame of tools/generate_test_audio.py's procedural signal,
 * encoded from a fresh libgsm state. No recording supplies fallback content.
 * tests/test_generated_audio.py verifies regeneration from the recipe. */
static const uint8_t s_generated_fallback[TCH_AUDIO_FIXTURE_FRAME_BYTES] = {
    0xd1, 0x69, 0xcb, 0xa5, 0x5a, 0x50, 0x2d, 0x7f,
    0xac, 0x91, 0xb6, 0xdb, 0x5c, 0x22, 0x89, 0x24,
    0x6d, 0xcb, 0x1b, 0xc6, 0x62, 0x34, 0x02, 0x92,
    0xc6, 0xdd, 0xd2, 0x42, 0x46, 0xdb, 0x68, 0x15,
    0xbe
};

static int load_frames(void)
{
    const char *override = getenv("TCHFILL_FR");
    const char *fish_env = getenv("GSM_TCH_FISH_FR");
    const char *path = override && *override ? override : fish_env;
    FILE *file;
    size_t n;

    if (!path || !*path)
        path = "tests/fixtures/gsm-fr-audio/fish.fr";
    file = fopen(path, "rb");
    if (file) {
        n = fread(s_frames, TCH_AUDIO_FIXTURE_FRAME_BYTES,
                  TCH_AUDIO_FIXTURE_MAX_FRAMES, file);
        if (fgetc(file) != EOF)
            n = 0u; /* reject an incomplete/truncated final codec frame */
        fclose(file);
        s_count = (unsigned)n;
    }
    if (!s_count && !(override && *override) && !(fish_env && *fish_env)) {
        memcpy(s_frames[0], s_generated_fallback, sizeof s_generated_fallback);
        s_count = 1u;
    }
    return s_count != 0u;
}

int tch_audio_fixture_init(void)
{
    if (!s_tried) {
        s_tried = 1;
        (void)load_frames();
    }
    return s_count != 0u;
}

const uint8_t *tch_audio_fixture_frames(void)
{
    return tch_audio_fixture_init() ? &s_frames[0][0] : NULL;
}

unsigned tch_audio_fixture_frame_count(void)
{
    (void)tch_audio_fixture_init();
    return s_count;
}

void tch_audio_fixture_reset(void)
{
    s_count = 0u;
    s_tried = 0;
    s_identity_tried = 0;
    s_imsi_override[0] = '\0';
    s_smsc[0] = '\0';
}

int tch_audio_fixture_live_peer_imsi(const char *fallback_imsi,
                                    char *imsi, size_t imsi_cap)
{
    /* Only the host overrides live for the whole process. A mounted SIM
     * can change after boot, including on the first browser restore. */
    if (!s_identity_tried) {
        const char *env_imsi = getenv("GSM_LIVE_PEER_IMSI");
        const char *env_smsc = getenv("GSM_LIVE_PEER_SMSC");
        snprintf(s_imsi_override, sizeof s_imsi_override, "%s", env_imsi ? env_imsi : "");
        snprintf(s_smsc, sizeof s_smsc, "%s",
                 env_smsc && *env_smsc ? env_smsc : "98765");
        s_identity_tried = 1;
    }
    const char *target = s_imsi_override[0] ? s_imsi_override : fallback_imsi;
    if (!imsi || !target || strlen(target) >= imsi_cap)
        return 0;
    /* Machine configuration passes its fallback in the output buffer. */
    memmove(imsi, target, strlen(target) + 1u);
    return 1;
}

int tch_audio_fixture_live_peer_identity(const char *fallback_imsi,
                                         char *imsi, size_t imsi_cap,
                                         char *smsc, size_t smsc_cap)
{
    if (!smsc || !tch_audio_fixture_live_peer_imsi(fallback_imsi, imsi, imsi_cap) ||
        strlen(s_smsc) >= smsc_cap)
        return 0;
    memcpy(smsc, s_smsc, strlen(s_smsc) + 1u);
    return 1;
}
