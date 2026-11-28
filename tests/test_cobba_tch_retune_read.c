#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts_ports.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_gmsk.h"
#include "gsm/radio/radio_api.h"
#include "gsm/radio/radio_ports.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* TCH-retune read contract (3310 TCH stall).
 * The BTS keeps transmitting after the assignment binds, but the DSP holds
 * its stream switch shut across the retune (port 0x03=0 -> rx_enabled=0).
 * Real air does not stop for that switch, and the DSP's TCH sync reads must
 * see it to reopen.  While a locked TCH assignment is installed, reads serve
 * live air instead of reporting RX_CLOSED.  SDCCH-shut reads keep the legacy
 * RX_CLOSED behavior (byte-identical). */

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

static void install_assignment(uint8_t channel_type)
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
    assert(g_rf.bts.frozen);
    /* Locked cell (test_cobba_contract precedent): the TCH under test is
     * installed on a camped, SCH-committed cell. */
    g_rf.bts_locked = 1;

    memset(&assignment, 0, sizeof assignment);
    assignment.valid = 1u;
    assignment.locked = 1u;
    assignment.config_frozen = 1u;
    assignment.channel_type = channel_type;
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

static void enable_silence_filler(void)
{
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(g_rf));
    assert(cobba_rf_tchfill_set_codec_frame(
               &cobba_owner, gsm_tch_fs_silence_frame, 5u) == 1);
    assert(g_rf.radio.tchfill.on && g_rf.radio.tchfill.wave_ready);
}

/* Park the air cursor on FN0 TN1 (a TCH traffic burst, mod26=0). */
static void park_tch_cursor(void)
{
    g_rf.bts_on = 1;
    g_rf.bts_locked = 1;
    g_rf.bts_emit_qs = 625u;
    g_rf.bts_phase_qs = 0u;
    g_rf.radio.on = 1u;
}

/* TCH assigned + stream shut: reads must serve live air, not RX_CLOSED. */
static void test_tch_shut_serves_air(void)
{
    CobbaRfOwner owner;
    CobbaRfSampleResult got;

    cobba_rf_state_init(&g_rf);
    install_assignment(1u);
    g_rf.radio.legacy_rf_rx_window = 0u;
    enable_silence_filler();
    park_tch_cursor();

    owner = cobba_rf_owner_from_state(&g_rf);
    cobba_rf_set_rx_enabled(&owner, 0);
    assert(g_rf.handset.rx_enabled == 0u);

    /* Read through the public path only: no direct-serve call may prime
     * the state. Bearer-exact sample values belong to the serve tests. */
    got = cobba_rf_sample_result(&owner, 1u, NULL);
    printf("tch-shut-read: qs=%llu fn=%u pos=%u status=0x%x src=%d val=0x%04x\n",
           (unsigned long long)got.source_qs, got.source_fn, got.source_pos,
           (unsigned)got.status, (int)got.source, (unsigned)got.value);
    if (got.status & COBBA_RF_SAMPLE_STATUS_RX_CLOSED) {
        printf("FAIL tch-shut: status 0x%x has RX_CLOSED, want live air\n",
               (unsigned)got.status);
        exit(1);
    }
    /* Served live air at the requested cursor (not stale, not closed). */
    if (got.source != COBBA_RF_SAMPLE_SOURCE_DIRECT ||
        got.source_qs != 625u) {
        printf("FAIL tch-shut: not live DIRECT air (src=%d qs=%llu)\n",
               (int)got.source, (unsigned long long)got.source_qs);
        exit(1);
    }
    printf("tch-shut-read: shut TCH read serves live air PASS\n");
}

/* SDCCH assigned + stream shut: legacy RX_CLOSED is preserved. */
static void test_sdcch_shut_stays_closed(void)
{
    CobbaRfOwner owner;
    CobbaRfSampleResult got;

    cobba_rf_state_init(&g_rf);
    install_assignment(8u);
    g_rf.radio.legacy_rf_rx_window = 0u;
    park_tch_cursor();

    owner = cobba_rf_owner_from_state(&g_rf);
    cobba_rf_set_rx_enabled(&owner, 0);
    assert(g_rf.handset.rx_enabled == 0u);

    got = cobba_rf_sample_result(&owner, 1u, NULL);
    if (!(got.status & COBBA_RF_SAMPLE_STATUS_RX_CLOSED)) {
        printf("FAIL sdcch-shut: status 0x%x lacks RX_CLOSED\n",
               (unsigned)got.status);
        exit(1);
    }
    printf("sdcch-shut-read: shut SDCCH read stays RX_CLOSED PASS\n");
}

int main(void)
{
    test_tch_shut_serves_air();
    test_sdcch_shut_stays_closed();
    printf("cobba_tch_retune_read: TCH-retune air + SDCCH legacy PASS\n");
    return 0;
}
