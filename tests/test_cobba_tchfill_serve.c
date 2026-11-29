#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/bts/gsm_link_endpoint.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/gsm_radio_tch_audio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* TCH carrier serve-phase contract (3310 TCH stall).
 * The DSP syncs its training sequence on these normal bursts. HAGAR/ROM6
 * needs air-anchored serial serve from slot start + origin; the hardcoded
 * direct+56 lead that PLUSSA's ROM4 demod syncs to defeats the coherent
 * ROM6 loop, so the DSP spins in its sync kernel, no SABM ever goes out,
 * and the 0xE4 watchdog fires (0x68).
 * HAGAR test fails pre-fix; PLUSSA test pins legacy behavior pre/post. */

static CobbaRfState g_rf;

static CobbaRfBtsConfig canonical_bts(void)
{
    CobbaRfBtsConfig cfg;

    memset(&cfg, 0, sizeof cfg);
    cfg.plmn[0] = 0x02;
    cfg.plmn[1] = 0xF8;
    cfg.plmn[2] = 0x10;
    cfg.lac = 1u;
    cfg.cid = 1u;
    cfg.arfcn = 1u;
    cfg.bsic = 5u;
    cfg.ccch_conf = 0u;
    cfg.att = 1u;
    cfg.agch_assignment_valid = 1u;
    cfg.agch_tn = 1u;
    cfg.agch_subslot = 0u;
    cfg.agch_tsc = 5u;
    cfg.agch_arfcn = 1u;
    return cfg;
}

static void install_traffic_assignment(void)
{
    CobbaRfBtsConfig cfg = canonical_bts();
    GsmBtsRxAssignment assignment;
    uint32_t generation;

    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_tx_bridge_reset(&cobba_owner);
    CobbaRfOwner cobba_owner2 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_reconfigure_bts(&cobba_owner2, &cfg);
    CobbaRfOwner cobba_owner3 = cobba_rf_owner_from_state(&(g_rf));
    cobba_rf_align_sch(&cobba_owner3);
    assert(g_rf.bts_locked);
    assert(g_rf.bts.frozen);

    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = 1u;
    assignment.tn = 1u;
    assignment.subslot = 0u;
    assignment.tsc = 5u;
    assignment.arfcn = 1u;
    assignment.bsic = 5u;
    assignment.source_seq = 1u;
    assignment.transaction_seq = 1u;
    assignment.config_epoch = g_rf.bts.epoch;
    assignment.native_config_epoch = 0u;
    generation = g_rf.bts.assignment_generation + 1u;
    if (generation == 0u)
        generation = 1u;
    assignment.generation = generation;
    g_rf.bts.assignment_generation = generation;
    g_rf.radio.rx_assignment = assignment;
}

/* Lattice-correct expected group: diagonal interleave built on the real
 * absolute lattice at sb. */
static void expected_tchfill_group_at_qs(CobbaRadio *radio,
                                         CobbaHandset *handset,
                                         const uint8_t previous[GSM_TCH_FS_CODEC_BYTES],
                                         const uint8_t next[GSM_TCH_FS_CODEC_BYTES],
                                         unsigned tsc, uint64_t sb,
                                         int16_t out[4][336][2])
{
    uint8_t prev_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t next_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[GSM_TCH_FS_BURST_BITS];
    uint8_t bits[148];

    assert(gsm_tch_fs_encode(previous, prev_coded));
    assert(gsm_tch_fs_encode(next, next_coded));
    for (unsigned phase = 0; phase < 4u; ++phase) {
        for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; ++j)
            physical[j] = (uint8_t)(prev_coded[phase + 4u][j] |
                                    next_coded[phase][j]);
        gsm_normal_burst_steal(physical, tsc, 0u, 0u, bits);
        rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, sb, out[phase]);
    }
}

static void expected_tchfill_group_compat(CobbaRadio *radio,
                                          CobbaHandset *handset,
                                          const uint8_t previous[GSM_TCH_FS_CODEC_BYTES],
                                          const uint8_t next[GSM_TCH_FS_CODEC_BYTES],
                                          unsigned tsc,
                                          int16_t out[4][336][2])
{
    uint8_t prev_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t next_coded[GSM_TCH_FS_BURSTS][GSM_TCH_FS_BURST_BITS];
    uint8_t physical[GSM_TCH_FS_BURST_BITS];
    uint8_t bits[148];

    assert(gsm_tch_fs_encode(previous, prev_coded));
    assert(gsm_tch_fs_encode(next, next_coded));
    for (unsigned phase = 0; phase < 4u; ++phase) {
        for (unsigned j = 0; j < GSM_TCH_FS_BURST_BITS; ++j)
            physical[j] = (uint8_t)(prev_coded[phase + 4u][j] |
                                    next_coded[phase][j]);
        gsm_normal_burst_steal(physical, tsc, 0u, 0u, bits);
        rf_gmsk_laurent_2sps(radio, handset, bits, out[phase]);
    }
}

static int16_t tchfill_serial_ref(int16_t wave[336][2], uint64_t start_qs,
                                  uint64_t air_qs)
{
    int16_t v = 0;
    assert(gsm_gmsk_serial_sample_at_qs(wave, 336u, start_qs, air_qs,
                                        &v) == 1);
    return v;
}

static void enable_silence_filler(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    assert(cobba_rf_tchfill_set_codec_frame(
               &cobba_owner, gsm_tch_fs_silence_frame, 5u) == 1);
    assert(g_rf.radio.tchfill.on && g_rf.radio.tchfill.wave_ready);
}

/* HAGAR (origin-zero) TCH carrier serve at odd air origins. Fails pre-fix. */
static void test_hagar_tchfill_serve_serial(void)
{
    static const unsigned fns[] = { 0u, 1u, 2u, 3u };
    static const unsigned offsets[] = { 0u, 1u, 2u, 3u, 55u, 56u, 57u,
                                        100u, 335u, 670u };
    unsigned fi, i;

    cobba_rf_state_init(&g_rf);
    install_traffic_assignment();
    g_rf.radio.legacy_rf_rx_window = 0u;
    enable_silence_filler();

    for (fi = 0u; fi < sizeof fns / sizeof fns[0]; ++fi) {
        uint64_t sb = (uint64_t)fns[fi] * 5000u + 625u;
        unsigned phase = fns[fi] & 3u;
        int16_t expected[4][336][2];
        unsigned probed = 0u;

        assert((sb & 1u) != 0u);
        expected_tchfill_group_at_qs(&g_rf.radio, &g_rf.handset,
                                     gsm_tch_fs_silence_frame,
                                     gsm_tch_fs_silence_frame, 5u, sb,
                                     expected);
        /* Teeth: lattice build differs from compat build (fix-independent). */
        {
            int16_t legacy[4][336][2];

            expected_tchfill_group_compat(&g_rf.radio, &g_rf.handset,
                                          gsm_tch_fs_silence_frame,
                                          gsm_tch_fs_silence_frame, 5u,
                                          legacy);
            assert(memcmp(expected, legacy, sizeof expected) != 0);
        }
        for (i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
            uint64_t air_qs = sb + offsets[i];
            int16_t sample = INT16_MIN;
            int rc;

            ++probed;
            rc = rf_bts_tchfill_sample(
                &g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on, 1, air_qs, fns[fi],
                625u + offsets[i], 1u, &sample);
            assert(rc == 1);
            assert(sample == tchfill_serial_ref(expected[phase], sb,
                                                air_qs));
        }
        assert(probed > 0u);
    }
}

static void test_a5_traffic_per_frame(void)
{
    const uint8_t kc[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const unsigned frames[] = {11u, 13u, 14u, 15u, 16u};
    CobbaRadio *radio = &g_rf.radio;
    CobbaHandset *handset = &g_rf.handset;

    cobba_rf_state_init(&g_rf);
    install_traffic_assignment();
    radio->legacy_rf_rx_window = 0u;
    enable_silence_filler();
    uint32_t generation = radio->rx_assignment.generation;
    assert(gsm_bts_cipher_arm(&g_rf.bts, generation, 1, kc));
    assert(gsm_bts_cipher_enable_downlink(&g_rf.bts, generation, 11));
    for (unsigned i = 0; i < sizeof frames / sizeof *frames; ++i) {
        unsigned fn = frames[i];
        unsigned phase = (fn - (fn > 12u)) & 3u;
        uint64_t start = (uint64_t)fn * 5000u + 625u;
        uint8_t bits[148];
        int16_t expected[336][2], sample;
        gsm_normal_burst_steal(radio->tchfill.data_bits[phase], 5, 0, 0, bits);
        gsm_a5_1_normal_burst(bits, kc, fn, GSM_A5_DOWNLINK);
        rf_gmsk_laurent_2sps_at_qs(radio, handset, bits, start, expected);
        assert(memcmp(expected, radio->tchfill.wave[phase], sizeof expected) != 0);
        for (unsigned offset = 0; offset < 625u; ++offset) {
            assert(rf_bts_tchfill_sample(&g_rf.bts, radio, handset, g_rf.bts_on,
                        1, start + offset, fn, 625u + offset, 1u, &sample));
            assert(sample == tchfill_serial_ref(expected, start, start + offset));
        }
    }
}

/* PLUSSA (legacy window) TCH carrier serve. Passes pre/post fix. */
static void test_plussa_tchfill_serve_origin(void)
{
    static const unsigned fns[] = { 0u, 1u, 2u, 3u };
    static const unsigned offsets[] = { 0u, 55u, 56u, 57u, 100u, 335u,
                                        670u };
    unsigned fi, i;

    cobba_rf_state_init(&g_rf);
    install_traffic_assignment();
    g_rf.radio.legacy_rf_rx_window = 1u;
    enable_silence_filler();

    for (fi = 0u; fi < sizeof fns / sizeof fns[0]; ++fi) {
        uint64_t sb = (uint64_t)fns[fi] * 5000u + 625u;
        unsigned phase = fns[fi] & 3u;
        int16_t (*wave)[336][2] = g_rf.radio.tchfill.wave;
        unsigned probed = 0u;

        for (i = 0u; i < sizeof offsets / sizeof offsets[0]; ++i) {
            uint64_t air_qs = sb + 56u + offsets[i];
            int16_t sample = INT16_MIN;
            int rc;

            ++probed;
            rc = rf_bts_tchfill_sample(
                &g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on, 1, air_qs, fns[fi],
                625u + 56u + offsets[i], 1u, &sample);
            assert(rc == 1);
            assert(sample == wave[phase][offsets[i] >> 1u]
                                     [offsets[i] & 1u]);
        }
        assert(probed > 0u);
        /* Guard region: slot_pos < 56 serves zero. */
        for (i = 0u; i < 2u; ++i) {
            unsigned g = i == 0u ? 0u : 55u;
            uint64_t air_qs = sb + g;
            int16_t sample = INT16_MIN;

            assert(rf_bts_tchfill_sample(
                       &g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on, 1, air_qs,
                       fns[fi], 625u + g, 1u, &sample) == 1);
            assert(sample == 0);
        }
    }
}

/* Explicit network source mode: the queued network frame is the only
 * speech source.  Underrun and erasure render the reviewed GSM 06.11
 * silence frame; packet loss never falls through to fixture audio, local
 * echo, or the diagnostic playlist.  Diagnostic switches stay inert. */
static void test_tchfill_net_source_selects_queued_frame(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame net;
    CobbaRfOwner owner;
    uint32_t epoch;
    uint32_t generation;

    cobba_rf_state_init(&g_rf);
    install_traffic_assignment();
    epoch = g_rf.radio.rx_assignment.config_epoch;
    generation = g_rf.radio.rx_assignment.generation;

    assert(gsm_radio_tch_audio_bind(&g_rf.bts, &g_rf.radio));
    assert(gsm_radio_tch_audio_set(&g_rf.bts, &g_rf.radio,
                                   GSM_RADIO_TCH_AUDIO_NET, 1));
    enable_silence_filler();

    /* Diagnostic switches must not influence the network selection. */
    g_rf.observer.fill_fs = 1u;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    gsm_link_media_sync(&ep, 0u, 0u, epoch, generation);
    g_rf.bts.link_port = &ep;

    /* Queued network frame wins for its group (FN 13..16 = group 3).
     * The payload keeps the 0xD GSM-FR signature nibble the encoder
     * requires, with bits flipped exactly like the bridge UL fixtures. */
    memset(&net, 0, sizeof net);
    net.seq = 11u;
    net.media_ts = 3u * GSM_LINK_FRAME_SAMPLES;
    net.kind = GSM_LINK_FRAME_SPEECH;
    memcpy(net.codec, gsm_tch_fs_silence_frame, sizeof net.codec);
    net.codec[1] ^= 0x5Au;
    net.codec[12] ^= 0xC3u;
    net.codec[31] ^= 0x6Du;
    assert(gsm_link_dl_deliver(&ep, &net));
    g_rf.radio.fn = 13u;
    owner = cobba_rf_owner_from_state(&g_rf);
    assert(cobba_rf_tchfill_advance(&owner, 13u) == 1);
    assert(g_rf.radio.tchfill.fr_group == 3u);
    assert(!memcmp(g_rf.radio.tchfill.previous_codec, net.codec,
                   sizeof net.codec));

    /* Underrun renders silence, never fixture audio or echo. */
    g_rf.radio.fn = 17u;
    owner = cobba_rf_owner_from_state(&g_rf);
    assert(cobba_rf_tchfill_advance(&owner, 17u) == 1);
    assert(g_rf.radio.tchfill.fr_group == 4u);
    assert(!memcmp(g_rf.radio.tchfill.previous_codec,
                   gsm_tch_fs_silence_frame, GSM_TCH_FS_CODEC_BYTES));

    /* Erasure-kind frames render silence too. */
    memset(&net, 0, sizeof net);
    net.seq = 12u;
    net.media_ts = 5u * GSM_LINK_FRAME_SAMPLES;
    net.kind = GSM_LINK_FRAME_ERASURE;
    assert(gsm_link_dl_deliver(&ep, &net));
    g_rf.radio.fn = 21u;
    owner = cobba_rf_owner_from_state(&g_rf);
    assert(cobba_rf_tchfill_advance(&owner, 21u) == 1);
    assert(g_rf.radio.tchfill.fr_group == 5u);
    assert(!memcmp(g_rf.radio.tchfill.previous_codec,
                   gsm_tch_fs_silence_frame, GSM_TCH_FS_CODEC_BYTES));

    /* The wire carries no codec bytes for SID, erasure or no-data. These
     * ordinary DTX records must keep a real carrier alive, then admit the
     * next speech frame without re-enabling or resetting the call. */
    static const uint8_t quiet_kinds[] = {
        GSM_LINK_FRAME_SID, GSM_LINK_FRAME_ERASURE, GSM_LINK_FRAME_NO_DATA
    };
    for (unsigned i = 0u; i < 6u; ++i) {
        unsigned group = 6u + i;
        unsigned traffic = group * 4u;
        unsigned mod = traffic % 24u;
        unsigned fn = (traffic / 24u) * 26u + mod + (mod >= 12u);
        memset(&net, 0, sizeof net);
        net.seq = 13u + i;
        net.media_ts = group * GSM_LINK_FRAME_SAMPLES;
        net.kind = i & 1u ? GSM_LINK_FRAME_SPEECH : quiet_kinds[i / 2u];
        if (i & 1u) {
            memcpy(net.codec, gsm_tch_fs_silence_frame, sizeof net.codec);
            net.codec[12] ^= 0xC3u;
        }
        assert(gsm_link_dl_deliver(&ep, &net));
        assert(cobba_rf_tchfill_advance(&owner, fn) == 1);
        assert(g_rf.radio.tchfill.on && g_rf.radio.tchfill.wave_ready);
        assert(g_rf.radio.tchfill.fr_group == group);
        assert(!memcmp(g_rf.radio.tchfill.previous_codec,
                       i & 1u ? net.codec : gsm_tch_fs_silence_frame,
                       GSM_TCH_FS_CODEC_BYTES));
        int16_t sample;
        assert(rf_bts_tchfill_sample(&g_rf.bts, &g_rf.radio, &g_rf.handset, g_rf.bts_on,
                   1, (uint64_t)fn * 5000u + 625u, fn, 625u, 1u,
                   &sample) == 1);
    }

    g_rf.bts.link_port = NULL;
}

int main(void)
{
    setenv("DSP54_RFMODEL", "1", 1);
    setenv("DSP54_RF_BTS", "1", 1);
    setenv("DSP54_RF_BTS_PHASE", "17", 1);
    setenv("DSP54_RF_FCCH", "1", 1);
    setenv("DSP54_RF_FIFOPROV", "1", 1);
    setenv("DSP54_RF_UA_TRACE", "1", 1);
    setenv("DSP54_RF_CAPTURE_P03_PIPELINE", "1", 1);

    test_a5_traffic_per_frame();
    test_plussa_tchfill_serve_origin();
    test_hagar_tchfill_serve_serial();
    test_tchfill_net_source_selects_queued_frame();

    puts("cobba_tchfill_serve: PLUSSA direct + HAGAR serial + net source PASS");
    return 0;
}
