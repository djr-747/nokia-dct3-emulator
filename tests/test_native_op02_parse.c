/* Focused regression: native MDISND op-02 de-wrap (gsm_radio_native.c).
 *
 * Grounding: 3310 MT leg (COSIM) MOTCH capture /tmp/kb-3310-motch.log.
 * The MCU posts op-02 tune records; the bridge de-wraps them natively
 * (c54x_native_op02_commit) without DSP-firmware help. These vectors are
 * the exact observed payloads:
 *   V_SDCCH80  host=114825418  SDCCH identity confirm (logical 0x80)
 *   V_TCH_C1   host=352584787  TCH/F tune (logical 0xC1, tn 1)
 *   V_SDCCH50  host=97355550   SDCCH variant the native path defers (0x50)
 * The DSP-side dispatch gate ([0x54D] bit3, ROM6 2D8F) eats these records
 * in COSIM; the native commit is the only path that binds the radio, so
 * lock its contract here. No behavior change in this file's scope. */

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "gsm/radio/radio_api.h"

/* Observed op-02 #4: SDCCH identity confirm, logical 0x80, arfcn 0x140. */
static const uint8_t V_SDCCH80[20] = {
    0x04, 0x05, 0x05, 0x00, 0x02, 0x71, 0x01, 0x80,
    0x80, 0x00, 0x01, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00
};

/* Observed op-02 #9: TCH/F tune, logical 0xC1 -> type 1, tn 1. */
static const uint8_t V_TCH_C1[20] = {
    0x04, 0x05, 0x05, 0x00, 0x00, 0x00, 0x01, 0x2f,
    0xc1, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x04,
    0x00, 0x00, 0x00, 0x00
};

/* Observed op-02 #1: SDCCH variant (logical 0x50) the native path
 * must refuse; those records belong to the DSP-firmware intake. */
static const uint8_t V_SDCCH50[20] = {
    0x04, 0x05, 0x05, 0x00, 0x00, 0x00, 0x00, 0x50,
    0x50, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x06, 0x2d
};

int main(void)
{
    CobbaRfNativeChannelConfig cfg;
    /* 5110 post-SMS return to serving channel, captured without mutation. */
    const uint8_t idle[20] = {
        0x04, 0x05, 0x05, 0x02, 0, 0, 0, 0x11,
        0x60, 0, 0, 1, 0, 0, 0, 0, 0, 0x29, 0x70, 0
    };
    assert(cobba_rf_native_channel_parse(idle, sizeof idle, &cfg) == 1);
    assert(cfg.logical_channel == 0x60u && cfg.arfcn == 1u);
    assert(cfg.channel_type == 0u && cfg.tn == 0u && cfg.subslot == 0u);

    memset(&cfg, 0xA5, sizeof cfg);
    assert(cobba_rf_native_channel_parse(V_SDCCH80, sizeof V_SDCCH80,
                                         &cfg) == 1);
    assert(cfg.logical_channel == 0x80u);
    assert(cfg.arfcn == 0x140u);

    memset(&cfg, 0xA5, sizeof cfg);
    assert(cobba_rf_native_channel_parse(V_TCH_C1, sizeof V_TCH_C1,
                                         &cfg) == 1);
    assert(cfg.channel_type == 1u);
    assert(cfg.tn == 1u);
    assert(cfg.subslot == 0u);
    assert(cfg.logical_channel == 0xC1u);
    assert(cfg.arfcn == 1u);

    memset(&cfg, 0xA5, sizeof cfg);
    assert(cobba_rf_native_channel_parse(V_SDCCH50, sizeof V_SDCCH50,
                                         &cfg) == 0);

    memset(&cfg, 0, sizeof cfg);
    assert(cobba_rf_native_channel_parse(V_TCH_C1, 11u, &cfg) == 0);
    assert(cobba_rf_native_channel_parse(NULL, 20u, &cfg) == 0);
    assert(cobba_rf_native_channel_parse(V_TCH_C1, sizeof V_TCH_C1,
                                         NULL) == 0);

    printf("native-op02-parse: vectors ok\n");
    return 0;
}
