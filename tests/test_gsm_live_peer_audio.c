#include "gsm/radio/gsm_radio_tch_audio.h"

#include <assert.h>
#include <stdint.h>
#include <string.h>

static unsigned nonzero_bytes(const uint8_t *bytes, unsigned length)
{
    unsigned nonzero = 0u;

    for (unsigned i = 0u; i < length; ++i)
        nonzero += bytes[i] != 0u;
    return nonzero;
}

static void test_fish_is_deterministic_and_advances(void)
{
    GsmBtsState bts = {0};
    CobbaRadio radio = {0};
    uint8_t fish_source[2u][GSM_TCH_FS_CODEC_BYTES];
    uint8_t first[GSM_TCH_FS_CODEC_BYTES];
    uint8_t repeat[GSM_TCH_FS_CODEC_BYTES];
    uint8_t next[GSM_TCH_FS_CODEC_BYTES];

    for (unsigned frame = 0u; frame < 2u; ++frame)
        for (unsigned i = 0u; i < GSM_TCH_FS_CODEC_BYTES; ++i)
            fish_source[frame][i] =
                (uint8_t)(0x20u + frame * 0x30u + i * 3u);
    gsm_radio_tch_audio_reset();

    assert(gsm_radio_tch_audio_bind(&bts, &radio));
    assert(gsm_radio_tch_audio_set_fish_source(
        &radio, &fish_source[0][0], 2u));
    assert(gsm_radio_tch_audio_bound(&radio));
    assert(!gsm_radio_tch_audio_active(&radio));
    assert(gsm_radio_tch_audio_set(&bts, &radio,
                                   GSM_RADIO_TCH_AUDIO_FISH, 1));
    assert(gsm_radio_tch_audio_active(&radio));
    assert(gsm_radio_tch_audio_mode(&radio) == GSM_RADIO_TCH_AUDIO_FISH);

    assert(gsm_radio_tch_audio_fish_frame(&radio, 0u, first));
    assert(gsm_radio_tch_audio_fish_frame(&radio, 0u, repeat));
    assert(memcmp(first, repeat, sizeof first) == 0);
    assert(nonzero_bytes(first, sizeof first) != 0u);

    assert(gsm_radio_tch_audio_fish_frame(&radio, 1u, next));
    assert(nonzero_bytes(next, sizeof next) != 0u);
    assert(memcmp(first, next, sizeof first) != 0);

    assert(!gsm_radio_tch_audio_group_ready(&radio, 0u));
    gsm_radio_tch_audio_mark_group(&radio, 0u);
    assert(gsm_radio_tch_audio_group_ready(&radio, 0u));
    assert(!gsm_radio_tch_audio_group_ready(&radio, 1u));
    gsm_radio_tch_audio_mark_group(&radio, 1u);
    assert(!gsm_radio_tch_audio_group_ready(&radio, 0u));
    assert(gsm_radio_tch_audio_group_ready(&radio, 1u));

    radio.tchfill.on = radio.tchfill.wave_ready = radio.tchfill.previous_valid = 1u;
    assert(gsm_radio_tch_audio_set(&bts, &radio,
                                   GSM_RADIO_TCH_AUDIO_FISH, 0));
    assert(!radio.tchfill.on && !radio.tchfill.wave_ready && !radio.tchfill.previous_valid);
    assert(!radio.tchfill.explicit_disable);
    assert(!gsm_radio_tch_audio_active(&radio));
    assert(!gsm_radio_tch_audio_group_ready(&radio, 1u));
}

static void install_tch_assignment(CobbaRadio *radio)
{
    GsmBtsRxAssignment *assignment = &radio->rx_assignment;

    memset(assignment, 0, sizeof *assignment);
    assignment->generation = 7u;
    assignment->config_epoch = 11u;
    assignment->native_config_epoch = 13u;
    assignment->valid = 1u;
    assignment->locked = 1u;
    assignment->config_frozen = 1u;
    assignment->channel_type = 1u;
    assignment->tn = 2u;
    assignment->subslot = 0u;
    assignment->tsc = 5u;
    assignment->bsic = 5u;
    assignment->arfcn = 42u;
}

static GsmBtsTchFsUlFrame make_frame(uint64_t sequence, uint32_t burst_fn,
                                     uint8_t codec_seed)
{
    GsmBtsTchFsUlFrame frame = {0};

    frame.seq = sequence;
    frame.source_generation = 7u;
    frame.config_epoch = 11u;
    frame.assignment_generation = 7u;
    frame.native_config_epoch = 13u;
    frame.burst_fn[4u] = burst_fn;
    frame.burst_fn[7u] = burst_fn + 3u;
    frame.arfcn = 42u;
    frame.bsic = 5u;
    frame.tn = 2u;
    frame.subslot = 0u;
    frame.tsc = 5u;
    for (unsigned i = 0u; i < GSM_TCH_FS_CODEC_BYTES; ++i)
        frame.codec[i] = (uint8_t)(codec_seed + (uint8_t)(i * 3u));
    return frame;
}

static void test_echo_accepts_only_new_matching_frames(void)
{
    GsmBtsState bts = {0};
    CobbaRadio radio = {0};
    GsmBtsTchFsUlFrame frame;
    GsmBtsTchFsUlFrame rejected;
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t untouched[GSM_TCH_FS_CODEC_BYTES];
    uint32_t group = UINT32_MAX;

    assert(gsm_radio_tch_audio_bind(&bts, &radio));
    install_tch_assignment(&radio);
    assert(gsm_radio_tch_audio_set(&bts, &radio,
                                   GSM_RADIO_TCH_AUDIO_ECHO, 1));
    assert(gsm_radio_tch_audio_mode(&radio) == GSM_RADIO_TCH_AUDIO_ECHO);

    frame = make_frame(100u, 13u, 0x21u);
    memset(codec, 0xa5, sizeof codec);
    assert(gsm_radio_tch_audio_echo_accept(&radio, &frame, codec, &group));
    assert(memcmp(codec, frame.codec, sizeof codec) == 0);
    /* UL FN13..16 completes group 3. Its speech cannot be transmitted in
     * that elapsed DL group; the complete return starts at group 4. */
    assert(group == 4u);

    gsm_radio_tch_audio_mark_group(&radio, group);
    assert(!gsm_radio_tch_audio_group_ready(&radio, 3u));
    assert(gsm_radio_tch_audio_group_ready(&radio, 4u));

    memcpy(untouched, codec, sizeof untouched);
    assert(!gsm_radio_tch_audio_echo_accept(&radio, &frame, codec, &group));
    assert(memcmp(codec, untouched, sizeof codec) == 0);

    rejected = make_frame(99u, 13u, 0x31u);
    assert(!gsm_radio_tch_audio_echo_accept(&radio, &rejected, codec, &group));
    assert(memcmp(codec, untouched, sizeof codec) == 0);

    rejected = make_frame(101u, 13u, 0x41u);
    rejected.bsic++;
    assert(!gsm_radio_tch_audio_echo_accept(&radio, &rejected, codec, &group));
    assert(memcmp(codec, untouched, sizeof codec) == 0);

    rejected = make_frame(102u, 13u, 0x49u);
    rejected.config_epoch++;
    assert(!gsm_radio_tch_audio_echo_accept(&radio, &rejected, codec, &group));
    assert(memcmp(codec, untouched, sizeof codec) == 0);

    /* A rejected tuple must not consume the next sequence number. */
    frame = make_frame(103u, 39u, 0x51u);
    memset(codec, 0xa5, sizeof codec);
    assert(gsm_radio_tch_audio_echo_accept(&radio, &frame, codec, &group));
    assert(memcmp(codec, frame.codec, sizeof codec) == 0);
    assert(group == 10u);

    /* The next four-traffic-burst group skips SACCH FN12 and idle FN25. */
    frame = make_frame(104u, 60u, 0x61u);
    assert(gsm_radio_tch_audio_echo_accept(&radio, &frame, codec, &group));
    assert(group == 15u); /* next group begins at FN65, skipping FN64 */
    frame = make_frame(105u, 73u, 0x71u);
    assert(gsm_radio_tch_audio_echo_accept(&radio, &frame, codec, &group));
    assert(group == 18u); /* next group begins at FN78, skipping FN77 */

    radio.tchfill.on = 1u;
    radio.tchfill.data_idle_generation = 7u;
    assert(gsm_radio_tch_audio_set(&bts, &radio,
                                   GSM_RADIO_TCH_AUDIO_ECHO, 0));
    assert(radio.tchfill.on && radio.tchfill.data_idle_generation == 7u);
    assert(!gsm_radio_tch_audio_active(&radio));
    assert(!gsm_radio_tch_audio_echo_accept(&radio, &frame, codec, &group));
}

int main(void)
{
    test_fish_is_deterministic_and_advances();
    test_echo_accepts_only_new_matching_frames();
    return 0;
}
