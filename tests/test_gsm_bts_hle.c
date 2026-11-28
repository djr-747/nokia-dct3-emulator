// HLE BTS/MDI adapter contract (refactor Phase 8.1).
//
// Pins immutable radio-event construction with epoch currency, and the
// SI-for-TC adapter against the same lab-cell vectors the SI builders
// carry (proving the adapter serves byte-identical broadcast content).
// Fail-closed paths (unfrozen state, NULL inputs) included.

#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_hle.h"

int main(void) {
    GsmBtsState st;
    GsmBtsConfig cfg;
    DspRadioEvent ev;
    uint8_t out[23];

    gsm_bts_init(&st);
    assert(gsm_bts_hle_si(&st, 0u, out) == 0);  /* unfrozen: fail closed */
    assert(gsm_bts_hle_si(0, 0u, out) == 0);
    assert(gsm_bts_hle_si(&st, 0u, 0) == 0);

    gsm_bts_lab_cell_defaults(&cfg);
    cfg.plmn[0] = 0x00u;
    cfg.plmn[1] = 0xF1u;
    cfg.plmn[2] = 0x10u;
    cfg.cid = 0x0001u;
    cfg.lac = 0x0001u;
    assert(gsm_bts_install(&st, &cfg) == 0);

    /* TC schedule serves the lab vectors through the adapter. */
    {
        static const uint8_t si1[23] = {
            0x55, 0x06, 0x19,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01,
            0x00, 0x00, 0x00, 0x2B
        };
        static const uint8_t si2[23] = {
            0x59, 0x06, 0x1A,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
            0xFF, 0x00, 0x00, 0x00
        };
        static const uint8_t si3[23] = {
            0x49, 0x06, 0x1B, 0x00, 0x01, 0x00, 0xF1, 0x10,
            0x00, 0x01, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B, 0x2B
        };
        static const uint8_t si4[23] = {
            0x31, 0x06, 0x1C, 0x00, 0xF1, 0x10, 0x00, 0x01,
            0x00, 0x00, 0x00, 0x00, 0x00, 0x2B, 0x2B, 0x2B,
            0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
        };
        assert(gsm_bts_hle_si(&st, 0u, out) == 1);
        assert(memcmp(out, si1, sizeof out) == 0);
        assert(gsm_bts_hle_si(&st, 1u, out) == 1);
        assert(memcmp(out, si2, sizeof out) == 0);
        assert(gsm_bts_hle_si(&st, 2u, out) == 1);
        assert(memcmp(out, si3, sizeof out) == 0);
        assert(gsm_bts_hle_si(&st, 3u, out) == 1);
        assert(memcmp(out, si4, sizeof out) == 0);
        assert(gsm_bts_hle_si(&st, 4u, out) == 1);
        assert(memcmp(out, si2, sizeof out) == 0);
        assert(gsm_bts_hle_si(&st, 7u, out) == 1);
        assert(memcmp(out, si4, sizeof out) == 0);
    }

    /* Radio events expire with the generation. */
    dsp_radio_event_init(&ev, DSP_RADIO_SI_REQUEST, GSM_AIR_BCCH, 51u, 0u, 1u);
    assert(ev.kind == DSP_RADIO_SI_REQUEST);
    assert(dsp_radio_event_current(&st, &ev) != 0);
    dsp_radio_event_init(&ev, DSP_RADIO_UL_BLOCK, GSM_AIR_CCCH_RACH, 52u, 0u, 9u);
    assert(dsp_radio_event_current(&st, &ev) == 0);
    dsp_radio_event_init(0, DSP_RADIO_PAGE_REQ, GSM_AIR_CCCH_PCH, 0u, 0u, 0u);
    assert(dsp_radio_event_current(0, &ev) == 0);
    assert(dsp_radio_event_current(&st, 0) == 0);

    /* Uplink intents carry their data inline and expire with the generation. */
    {
        DspUplinkIntent in;
        static const uint8_t rach[1] = { 0x70u };
        static const uint8_t sabm[4] = { 0x03u, 0x2Fu, 0x01u, 0x00u };
        static const uint8_t long_data[30] = {
            0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u,
            0x08u, 0x09u, 0x0Au, 0x0Bu, 0x0Cu, 0x0Du, 0x0Eu, 0x0Fu,
            0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u,
            0x18u, 0x19u, 0x1Au, 0x1Bu, 0x1Cu, 0x1Du
        };

        dsp_uplink_intent_init(&in, DSP_UPLINK_RACH, GSM_AIR_CCCH_RACH,
                               52u, 0u, 1u, rach, sizeof rach);
        assert(in.kind == DSP_UPLINK_RACH);
        assert(in.len == 1u && in.data[0] == 0x70u);
        assert(dsp_uplink_intent_current(&st, &in) != 0);

        dsp_uplink_intent_init(&in, DSP_UPLINK_LAPDM, GSM_AIR_SDCCH,
                               100u, 1u, 1u, sabm, sizeof sabm);
        assert(in.len == sizeof sabm);
        assert(memcmp(in.data, sabm, sizeof sabm) == 0);
        assert(dsp_uplink_intent_current(&st, &in) != 0);

        /* Stale epoch dies at the boundary. */
        dsp_uplink_intent_init(&in, DSP_UPLINK_RACH, GSM_AIR_CCCH_RACH,
                               52u, 0u, 9u, rach, sizeof rach);
        assert(dsp_uplink_intent_current(&st, &in) == 0);

        /* Overlong input clamps to one L2 block, keeping the head bytes. */
        dsp_uplink_intent_init(&in, DSP_UPLINK_LAPDM, GSM_AIR_SDCCH,
                               100u, 1u, 1u, long_data, sizeof long_data);
        assert(in.len == DSP_UPLINK_MAX_BYTES);
        assert(memcmp(in.data, long_data, DSP_UPLINK_MAX_BYTES) == 0);

        /* NULL-safe, fail closed. */
        dsp_uplink_intent_init(0, DSP_UPLINK_RACH, GSM_AIR_CCCH_RACH,
                               0u, 0u, 0u, rach, sizeof rach);
        dsp_uplink_intent_init(&in, DSP_UPLINK_RACH, GSM_AIR_CCCH_RACH,
                               0u, 0u, 0u, 0, sizeof rach);
        assert(in.len == 0u);
        assert(dsp_uplink_intent_current(0, &in) == 0);
        assert(dsp_uplink_intent_current(&st, 0) == 0);
    }

    printf("gsm_bts_hle: OK\n");
    return 0;
}
