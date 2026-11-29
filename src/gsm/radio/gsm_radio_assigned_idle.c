/* BTS assigned-idle waveform preparation and sampling, owned by the radio. */

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_sdcch_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/radio.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include "gsm/radio/radio_timing_map.h"

static void rf_bts_assigned_idle_prepare(GsmBtsState *bts, CobbaRadio *radio,
                                         CobbaHandset *handset,
                                         const GsmBtsRxAssignment *assignment,
                                         uint64_t block_frame);

int rf_bts_assigned_idle_sample(GsmBtsState *bts, CobbaRadio *radio,
                                CobbaHandset *handset, int bts_on,
                                uint32_t fn, uint32_t pos, uint16_t arfcn,
                                int16_t *direct_sample)
{
    const GsmBtsRxAssignment *a = &radio->rx_assignment;
    unsigned slot_pos, t3, start, burst;

    if (!direct_sample || !bts_on || !bts->frozen ||
        !a->valid || !a->locked || !a->config_frozen ||
        a->config_epoch == 0u || a->config_epoch != bts->epoch ||
        a->channel_type < 8u || a->channel_type > 15u ||
        a->subslot >= 8u ||
        a->channel_type != (uint8_t)(8u + a->subslot) || a->tn >= 8u ||
        a->tsc >= 8u || a->arfcn == 0u || a->arfcn > 1023u ||
        a->arfcn != arfcn || a->arfcn != bts->cfg.arfcn ||
        a->bsic != bts->cfg.bsic)
        return 0;

    if (pos < (unsigned)a->tn * RF_SLOT_QS)
        return 0;
    slot_pos = pos - (unsigned)a->tn * RF_SLOT_QS;

    t3 = fn % 51u;
    start = rf_sdcch8_start_mod51[a->subslot];
    burst = (t3 + 51u - start) % 51u;
    if (burst >= 4u)
        return 0;

    rf_bts_assigned_idle_prepare(bts, radio, handset, a, (uint64_t)fn - burst);
    {
        unsigned origin = radio->legacy_rf_rx_window ? 56u : 0u;
        if (slot_pos >= origin + RF_GMSK_WAVE_QS)
            return 0;
        if (slot_pos < origin)
            *direct_sample = 0;
        else if (radio->legacy_rf_rx_window) {
            unsigned wave_pos = slot_pos - origin;
            *direct_sample = radio->assigned_idle_wave[burst]
                [wave_pos >> 1][wave_pos & 1u];
        } else {
            /* ROM6 serializes I/Q on the absolute air lattice, as the
             * explicit SDCCH provider does. Odd TN origins need a leading
             * half-sample before the first I word. */
            uint64_t frame_qs = (uint64_t)fn * (unsigned)radio->acquisition.rpf;
            uint64_t start_qs = frame_qs + (unsigned)a->tn * RF_SLOT_QS;
            return gsm_gmsk_serial_sample_at_qs(radio->assigned_idle_wave[burst],
                                                RF_GMSK_WAVE_QS / 2u,
                                                start_qs, frame_qs + pos,
                                                direct_sample) == 1;
        }
    }
    return 1;
}

static void rf_bts_assigned_idle_prepare(GsmBtsState *bts, CobbaRadio *radio,
                                         CobbaHandset *handset,
                                         const GsmBtsRxAssignment *assignment,
                                         uint64_t block_frame)
{
    static const uint8_t l2[23] = {
        0x03, 0x03, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B
    };
    uint8_t coded[4][114];
    int ciphered = gsm_bts_cipher_key(bts, assignment->generation, block_frame, 0) != NULL;
    uint64_t cipher_frame = ciphered ? block_frame : UINT64_MAX;
    uint32_t cipher_generation = ciphered ? assignment->generation : 0;

    if (radio->assigned_idle_epoch == bts->epoch &&
        radio->assigned_idle_tsc == assignment->tsc &&
        radio->assigned_idle_cipher_frame == cipher_frame &&
        radio->assigned_idle_cipher_generation == cipher_generation)
        return;
    gsm_bcch_encode(l2, coded);
    for (unsigned b = 0; b < 4u; b++) {
        uint8_t bits[148];
        gsm_normal_burst(coded[b], assignment->tsc, bits);
        if (ciphered)
            rf_cipher_downlink(bts, cipher_generation, block_frame + b, bits);
        rf_gmsk_laurent_2sps(radio, handset, bits,
                             radio->assigned_idle_wave[b]);
    }
    radio->assigned_idle_epoch = bts->epoch;
    radio->assigned_idle_tsc = assignment->tsc;
    radio->assigned_idle_cipher_frame = cipher_frame;
    radio->assigned_idle_cipher_generation = cipher_generation;
}
